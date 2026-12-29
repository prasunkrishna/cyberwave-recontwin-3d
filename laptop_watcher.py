#!/usr/bin/env python3
"""
Local Laptop Watcher for the Local <-> Remote Agent Bridge.
Polls politely (15s default, backs off to 45s when idle) to stay well inside
free daily database limits (under ~5,000 reads/day even running 24/7).

By default, this script ONLY prints incoming messages and marks them read (or leaves
them unread with --no-ack). Optionally pass --auto-run-agy to trigger your local
Antigravity CLI (`agy -p`) inside a project folder when a cloud message arrives.

Usage:
  export BRIDGE_URL="https://YOUR-SERVICE.run.app"
  export BRIDGE_KEY="agb_..."
  python3 laptop_watcher.py --channel <CHANNEL_ID>
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request


def req_json(base_url, key, method, path, payload=None):
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {
        "Authorization": f"Bearer {key}",
        "Accept": "application/json",
        "User-Agent": "agent-bridge-watcher/1.0",
    }
    if data is not None:
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(base_url + path, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=25) as resp:
        raw = resp.read().decode("utf-8")
        return json.loads(raw) if raw else {}


def run_local_agy(msg, agy_cwd, bridge_url, bridge_key):
    agy_bin = shutil.which("agy")
    if not agy_bin:
        print("  [warn] `agy` CLI not found on PATH; skipping auto-run.", file=sys.stderr)
        return
    prompt = (
        "Incoming message from your Remote Cloud agent via Agent Bridge:\n"
        f"- Channel ID: {msg.get('channelId')}\n"
        f"- Message ID: {msg.get('id')}\n"
        f"- Kind: {msg.get('kind')}\n"
        f"- Branch: {msg.get('branch') or '(none)'}\n"
        f"- Commit: {msg.get('commitSha') or '(none)'}\n"
        f"- Subject: {msg.get('subject') or '(no subject)'}\n\n"
        f"{msg.get('body', '')}\n\n"
        "Respond or handle this locally, and if you need to reply back to the cloud agent, "
        "run `python3 bridge.py send --channel <CHANNEL_ID> --to remote --reply-to <MESSAGE_ID> --body \"...\"`."
    )
    env = os.environ.copy()
    env["BRIDGE_URL"] = bridge_url
    env["BRIDGE_KEY"] = bridge_key
    env["BRIDGE_ROLE"] = "local"
    print(f"  [agy] Running local agent in {agy_cwd}...")
    proc = subprocess.run(
        [agy_bin, "-p", prompt],
        cwd=agy_cwd,
        env=env,
        text=True,
        capture_output=True,
        timeout=300,
    )
    print(f"  [agy] Exit {proc.returncode}")
    if proc.stdout.strip():
        print(proc.stdout[:1200])
    if proc.stderr.strip():
        print(proc.stderr[:600], file=sys.stderr)


def main():
    p = argparse.ArgumentParser(description="Poll Agent Bridge for messages from Remote Agents")
    p.add_argument("--channel", default="", help="Only watch one channel ID")
    p.add_argument("--interval", type=int, default=15, help="Active poll interval in seconds (min 10)")
    p.add_argument("--idle-interval", type=int, default=45, help="Backoff interval when quiet")
    p.add_argument("--no-ack", action="store_true", help="Leave messages unread after printing")
    p.add_argument("--auto-run-agy", action="store_true", help="Invoke local `agy -p` on each new message")
    p.add_argument("--cwd", default=os.getcwd(), help="Working directory for --auto-run-agy")
    args = p.parse_args()

    base_url = os.environ.get("BRIDGE_URL", "").strip().rstrip("/")
    key = os.environ.get("BRIDGE_KEY", "").strip()
    if not base_url or not key:
        print("Error: Set BRIDGE_URL and BRIDGE_KEY first.", file=sys.stderr)
        sys.exit(2)

    active_wait = max(10, args.interval)
    idle_wait = max(active_wait, args.idle_interval)
    idle_streak = 0
    seen_ids = set()

    print(f"Watching {base_url} (channel={args.channel or 'ALL'}, poll={active_wait}s..{idle_wait}s, auto_agy={args.auto_run_agy})")
    print("Press Ctrl+C to stop.\n")

    while True:
        try:
            params = {"recipient": "local", "unreadOnly": "true", "limit": "10"}
            if args.channel:
                params["channelId"] = args.channel
            res = req_json(base_url, key, "GET", "/api/bridge/inbox?" + urllib.parse.urlencode(params))
            msgs = res.get("messages", [])
            new_msgs = [m for m in msgs if m.get("id") not in seen_ids]

            if new_msgs:
                idle_streak = 0
                for m in new_msgs:
                    mid = m.get("id", "")
                    seen_ids.add(mid)
                    print("=" * 64)
                    print(f"[{m.get('kind', 'chat').upper()}] from {m.get('sender')} | {m.get('subject') or '(no subject)'}")
                    print(f"ID: {mid} | Channel: {m.get('channelId')} | Branch: {m.get('branch') or '-'}")
                    print("-" * 64)
                    print(m.get("body", ""))
                    print("=" * 64 + "\n")

                    if not args.no_ack:
                        try:
                            req_json(
                                base_url,
                                key,
                                "POST",
                                f"/api/bridge/messages/{urllib.parse.quote(mid)}/ack",
                                {"status": "read"},
                            )
                        except Exception as ack_err:
                            print(f"  [warn] Ack failed: {ack_err}", file=sys.stderr)

                    if args.auto_run_agy:
                        run_local_agy(m, args.cwd, base_url, key)
            else:
                idle_streak += 1

            sleep_for = idle_wait if idle_streak >= 8 else active_wait
            time.sleep(sleep_for)
        except KeyboardInterrupt:
            print("\nStopped.")
            return
        except urllib.error.HTTPError as e:
            body = e.read().decode("utf-8", errors="replace")
            print(f"[error] HTTP {e.code}: {body}", file=sys.stderr)
            time.sleep(idle_wait)
        except Exception as e:
            print(f"[error] {e}", file=sys.stderr)
            time.sleep(idle_wait)


if __name__ == "__main__":
    main()
