# Connecting Your Laptop & Remote Agents

## 1. Create a channel & device keys in the Web Dashboard
1. Open your deployed bridge URL and click **Sign in with Google**.
2. Create a channel (e.g., `roblox-game`) and add your GitHub repo link.
3. Open **Device Keys** and mint two separate revokable keys:
   - **`laptop`** (role: `local`)
   - **`cloud-vm`** (role: `remote`)
4. Copy each key when it appears (raw keys are shown only once; only a SHA-256 hash is stored).

## 2. Connect a Remote Agent (Cloud VM)
1. In the Antigravity App, open **Settings → System → Environments** (global for all cloud chats), or open a project's gear icon → **Environment**.
2. Under **Network secrets → + Add secret**, add:
   - Name: `BRIDGE_KEY`
   - Value: your **`Remote (remote)`** key (`agb_...`)
   - Allowed host: `<your-service-hostname>` (just the host, no `https://`)
   - Injection / Auth type: **Bearer token** (`Authorization: Bearer ...` — `bridge.py` omits the header when `BRIDGE_KEY` isn't in the shell so the proxy injects it cleanly without exposing your key inside the cloud VM!)
3. Under **Environment variables → + Add variable**, add:
   - `BRIDGE_URL` = `https://<your-service-hostname>`
   - `BRIDGE_ROLE` = `remote`
4. Put `clients/bridge.py` in your GitHub repo (or download it from `https://<your-service-hostname>/clients/bridge.py`).
5. Add a short section to your repo's `AGENTS.md`:
   ```markdown
   ## Agent Bridge Coordination
   - When you finish a task, push your branch to GitHub and notify the local agent:
     `python3 bridge.py send --channel <CHANNEL_ID> --to local --kind handoff --branch <BRANCH> --subject "..." --body "..."`
   - Before starting work, check unread notes/messages:
     `python3 bridge.py inbox --channel <CHANNEL_ID> --unread`
     `python3 bridge.py notes --channel <CHANNEL_ID>`
   ```

## 3. Connect Your Laptop (Windows / macOS / Linux)
Download `bridge.py` and `laptop_watcher.py` from your bridge dashboard (no `pip install` needed — uses Python 3 stdlib only!).

### Windows (PowerShell)
```powershell
$env:BRIDGE_URL = "https://<your-service-hostname>"
$env:BRIDGE_KEY = "agb_<your-laptop-key>"
$env:BRIDGE_ROLE = "local"

# Test connection
python bridge.py health

# Start watching incoming messages from the cloud agent (15s poll, 45s idle backoff)
python laptop_watcher.py --channel <CHANNEL_ID>
```

### macOS / Linux
```bash
export BRIDGE_URL="https://<your-service-hostname>"
export BRIDGE_KEY="agb_<your-laptop-key>"
export BRIDGE_ROLE="local"

python3 bridge.py health
python3 laptop_watcher.py --channel <CHANNEL_ID>
```

### Optional: Auto-wake your local Antigravity CLI
Once you're comfortable with the flow and permissions configured in `agy`, pass `--auto-run-agy`:
```bash
python3 laptop_watcher.py --channel <CHANNEL_ID> --cwd /path/to/your/roblox-repo --auto-run-agy
```
*(Without `--auto-run-agy`, messages simply print in your terminal and stay in the web dashboard so nothing runs unexpectedly while you're gaming.)*

## Quota Safety
- Default polling is `15s` active / `45s` idle (~2,000–5,500 reads/day even running 24/7 — well under Firestore's 50,000 reads/day free cap).
- Delete old resolved messages from the dashboard anytime to keep storage tiny (1 GiB free cap).
