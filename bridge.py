#!/usr/bin/env python3
"""
Zero-dependency CLI client for the Local <-> Remote Agent Bridge.
Works on Windows, macOS, Linux, and Remote Agent sandboxes using Python 3 stdlib.

Environment variables:
  BRIDGE_URL  Base HTTPS URL of your deployed bridge (e.g. https://your-service.run.app)
  BRIDGE_KEY  Device key generated from the bridge dashboard (agb_...)
  BRIDGE_ROLE Default sender role for this machine: "local" or "remote"
"""
import argparse
import json
import os
import sys
import time
import urllib.error
import urllib.parse
import urllib.request


def get_config():
    url = os.environ.get("BRIDGE_URL", "").strip().rstrip("/")
    key = os.environ.get("BRIDGE_KEY", "").strip()
    if not url:
        print(
            "Error: Set BRIDGE_URL first.\n"
            "  Linux/macOS: export BRIDGE_URL='https://...' BRIDGE_KEY='agb_...'\n"
            "  Windows PS : $env:BRIDGE_URL='https://...'; $env:BRIDGE_KEY='agb_...'",
            file=sys.stderr,
        )
        sys.exit(2)
    return url, key


def api_request(method, path, payload=None, timeout=20):
    base_url, key = get_config()
    full_url = base_url + path
    data = None
    headers = {
        "Accept": "application/json",
        "User-Agent": "agent-bridge-cli/1.0",
    }
    if key:
        headers["Authorization"] = f"Bearer {key}"
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"

    req = urllib.request.Request(full_url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read().decode("utf-8")
            return json.loads(raw) if raw else {}
    except urllib.error.HTTPError as e:
        err_body = e.read().decode("utf-8", errors="replace")
        print(f"HTTP {e.code} {e.reason}: {err_body}", file=sys.stderr)
        if e.code == 401 and not key:
            print(
                "Hint: On your laptop, set BRIDGE_KEY='agb_...'. "
                "On Remote Agents, configure a Network secret with Bearer token auth for this host.",
                file=sys.stderr,
            )
        sys.exit(1)
    except urllib.error.URLError as e:
        print(f"Network error: {e.reason}", file=sys.stderr)
        sys.exit(1)


def print_json(obj):
    print(json.dumps(obj, indent=2, ensure_ascii=False))


def cmd_health(_args):
    print_json(api_request("GET", "/api/bridge/health"))


def cmd_channels(_args):
    res = api_request("GET", "/api/bridge/channels")
    print_json(res)


def cmd_create_channel(args):
    payload = {
        "name": args.name,
        "description": args.description or "",
        "repoUrl": args.repo_url or "",
        "defaultBranch": args.branch or "main",
    }
    print_json(api_request("POST", "/api/bridge/channels", payload))


def cmd_send(args):
    body = args.body
    if args.body_file:
        with open(args.body_file, "r", encoding="utf-8") as f:
            body = f.read()
    if not body:
        print("Error: Provide --body or --body-file.", file=sys.stderr)
        sys.exit(2)

    sender = args.sender or os.environ.get("BRIDGE_ROLE", "remote")
    payload = {
        "channelId": args.channel,
        "sender": sender,
        "recipient": args.to,
        "kind": args.kind,
        "subject": args.subject or "",
        "body": body,
        "branch": args.branch or "",
        "commitSha": args.commit or "",
        "replyTo": args.reply_to or "",
    }
    print_json(api_request("POST", "/api/bridge/send", payload))


def cmd_inbox(args):
    params = {}
    if args.channel:
        params["channelId"] = args.channel
    if args.recipient:
        params["recipient"] = args.recipient
    if args.unread:
        params["unreadOnly"] = "true"
    if args.limit:
        params["limit"] = str(args.limit)
    qs = ("?" + urllib.parse.urlencode(params)) if params else ""
    print_json(api_request("GET", "/api/bridge/inbox" + qs))


def cmd_ack(args):
    print_json(
        api_request(
            "POST",
            f"/api/bridge/messages/{urllib.parse.quote(args.message_id)}/ack",
            {"status": args.status},
        )
    )


def cmd_wait(args):
    deadline = time.time() + args.timeout
    interval = max(5, args.interval)
    recipient = args.recipient or os.environ.get("BRIDGE_ROLE", "remote")
    while True:
        params = {"recipient": recipient, "unreadOnly": "true", "limit": "10"}
        if args.channel:
            params["channelId"] = args.channel
        res = api_request("GET", "/api/bridge/inbox?" + urllib.parse.urlencode(params))
        msgs = res.get("messages", [])
        if msgs:
            print_json(res)
            return
        if time.time() >= deadline:
            print_json({"messages": [], "timedOut": True})
            return
        time.sleep(interval)


def cmd_notes(args):
    params = {"channelId": args.channel} if args.channel else {}
    qs = ("?" + urllib.parse.urlencode(params)) if params else ""
    print_json(api_request("GET", "/api/bridge/notes" + qs))


def cmd_note_set(args):
    content = args.content
    if args.content_file:
        with open(args.content_file, "r", encoding="utf-8") as f:
            content = f.read()
    sender = args.sender or os.environ.get("BRIDGE_ROLE", "remote")
    payload = {
        "channelId": args.channel,
        "title": args.title,
        "content": content or "",
        "updatedBy": sender,
    }
    if args.note_id:
        print_json(
            api_request(
                "PUT",
                f"/api/bridge/notes/{urllib.parse.quote(args.note_id)}",
                payload,
            )
        )
    else:
        print_json(api_request("POST", "/api/bridge/notes", payload))


def main():
    p = argparse.ArgumentParser(description="Local <-> Remote Agent Bridge CLI")
    sub = p.add_subparsers(dest="command", required=True)

    sub.add_parser("health", help="Verify bridge connectivity and key role").set_defaults(func=cmd_health)
    sub.add_parser("channels", help="List channels").set_defaults(func=cmd_channels)

    cc = sub.add_parser("create-channel", help="Create a channel")
    cc.add_argument("--name", required=True)
    cc.add_argument("--description", default="")
    cc.add_argument("--repo-url", default="")
    cc.add_argument("--branch", default="main")
    cc.set_defaults(func=cmd_create_channel)

    s = sub.add_parser("send", help="Send a message or handoff")
    s.add_argument("--channel", required=True)
    s.add_argument("--to", required=True, choices=["local", "remote", "all"])
    s.add_argument("--sender", choices=["local", "remote", "human"])
    s.add_argument("--kind", default="chat", choices=["chat", "handoff", "error", "status", "snippet"])
    s.add_argument("--subject", default="")
    s.add_argument("--body", default="")
    s.add_argument("--body-file", default="")
    s.add_argument("--branch", default="")
    s.add_argument("--commit", default="")
    s.add_argument("--reply-to", default="")
    s.set_defaults(func=cmd_send)

    inb = sub.add_parser("inbox", help="Read messages")
    inb.add_argument("--channel", default="")
    inb.add_argument("--recipient", choices=["local", "remote", "all"], default="")
    inb.add_argument("--unread", action="store_true")
    inb.add_argument("--limit", type=int, default=20)
    inb.set_defaults(func=cmd_inbox)

    a = sub.add_parser("ack", help="Mark a message read or done")
    a.add_argument("message_id")
    a.add_argument("--status", default="done", choices=["read", "done"])
    a.set_defaults(func=cmd_ack)

    w = sub.add_parser("wait", help="Poll until an unread message arrives")
    w.add_argument("--channel", default="")
    w.add_argument("--recipient", choices=["local", "remote", "all"], default="")
    w.add_argument("--timeout", type=int, default=180)
    w.add_argument("--interval", type=int, default=10)
    w.set_defaults(func=cmd_wait)

    n = sub.add_parser("notes", help="List shared context notes")
    n.add_argument("--channel", default="")
    n.set_defaults(func=cmd_notes)

    ns = sub.add_parser("note-set", help="Create or update a shared context note")
    ns.add_argument("--channel", required=True)
    ns.add_argument("--note-id", default="")
    ns.add_argument("--title", required=True)
    ns.add_argument("--content", default="")
    ns.add_argument("--content-file", default="")
    ns.add_argument("--sender", choices=["local", "remote", "human"])
    ns.set_defaults(func=cmd_note_set)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
