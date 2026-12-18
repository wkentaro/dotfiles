<h1 align="center">
  dotfiles
</h1>

<h4 align="center">
  My dotfiles.
</h4>

<div align="center">
  <a href="https://github.com/wkentaro/dotfiles/actions"><img src="https://github.com/wkentaro/dotfiles/workflows/CI/badge.svg"></a>
</div>

<br/>

<div align="center">
  <img src=".readme/screencast.gif" width="400px" />
</div>


## Usage

```bash
INSTALL_DIR=~/ghq/github.com/wkentaro/dotfiles  # you can change this location
git clone --recursive https://github.com/wkentaro/dotfiles.git $INSTALL_DIR && cd $INSTALL_DIR
make install
```

### Windows

`make install` is Unix-only. On Windows, install the dependencies and link
the cross-platform files by hand (symlinks need Developer Mode or admin):

```powershell
winget install dandavison.delta GitHub.cli jqlang.jq
gh auth login

$repo = "$HOME\ghq\github.com\wkentaro\dotfiles"
New-Item -ItemType Directory -Force "$HOME\.claude\hooks", "$HOME\.claude\rules" | Out-Null
@{
  'gitconfig' = '.gitconfig'
  'claude\settings.json' = '.claude\settings.json'
  'claude\keybindings.json' = '.claude\keybindings.json'
  'claude\statusline-command.sh' = '.claude\statusline-command.sh'
  'claude\hooks\herdr-tab-name.sh' = '.claude\hooks\herdr-tab-name.sh'
  'claude\rules\pstack-models.md' = '.claude\rules\pstack-models.md'
}.GetEnumerator() | ForEach-Object {
  New-Item -ItemType SymbolicLink -Path "$HOME\$($_.Value)" -Target "$repo\$($_.Key)"
}
```

## Tailnet

The tailnet is `whydah-hen.ts.net`. `lora` is its only server, tagged
`tag:server`, and also serves as a desktop. The other machines run no
services.

```
lora (tag:server)
├── svc:ai-gateway  https://ai-gateway.whydah-hen.ts.net  CLIProxyAPI
├── svc:files       https://files.whydah-hen.ts.net       dufs on ~/Dropbox
├── svc:executor    https://executor.whydah-hen.ts.net    Executor
└── go              http://go/                            golink
```

Each service runs on `lora` as a Tailscale Service named by its role,
such as `svc:ai-gateway`, on port 443. Its URL names no machine and no
port, so clients keep it when the service moves. People open services
through `go/` links, such as `go/ai`. Configs use the full
`https://<service>.whydah-hen.ts.net` name.

To add a service, add it to the tailnet policy's `autoApprovers` and
`grants`, define it on the admin console's Services page with endpoint
`tcp:443`, then publish it from `lora`:

```json
"autoApprovers": {"services": {"svc:<role>": ["tag:server"]}},
"grants": [{"src": ["wkentaro@github"], "dst": ["svc:<role>"], "ip": ["443"]}],
```

```bash
tailscale serve --service=svc:<role> --https=443 http://127.0.0.1:<port>
```

`lora` gets no MagicDNS record for a Service it hosts, so it needs an
`/etc/hosts` line with the Service's address from the admin console, as
for `ai-gateway` in [CLIProxyAPI quota](#cliproxyapi-quota).

On the tailnet, everything on `lora` connects as `tag:server`, not as
your user, including its browser and `ssh`. It reaches only what a
`tag:server` rule allows. These rules let it open other servers' web
ports, such as `go/`, and SSH into your devices:

```json
{"action": "accept", "src": ["tag:server"], "dst": ["tag:server:80,443"]},
{"action": "accept", "src": ["tag:server"], "dst": ["wkentaro@github:22"]},
```

Tailscale SSH from a tagged device into a user's device is refused
whatever the policy says, so SSH from `lora` uses OpenSSH.

[golink](https://github.com/tailscale/golink) serves the `go/` links. It
is its own tailnet node, `go`, in a container on `lora`. Start it once
with an auth key from the admin console's Keys page, tagged `tag:server`,
neither reusable nor ephemeral:

```bash
read -s TS_AUTHKEY
docker run -d --name golink --restart unless-stopped \
  -v golink-data:/home/nonroot -e TS_AUTHKEY="$TS_AUTHKEY" \
  ghcr.io/tailscale/golink:main
```

The node state lives in the `golink-data` volume, so the key is needed
only on the first run. Back up the links with
`curl -sSL http://go/.export > golink.jsonl`.

## Files

`svc:files` serves `lora`'s `~/Dropbox` read-only, so a page an agent
writes on any machine opens on a phone at
`https://files.whydah-hen.ts.net/<path under ~/Dropbox>` once Dropbox
syncs it. [dufs](https://github.com/sigoden/dufs) serves it with search
on. Its listings leave out dotfiles, but their URLs still answer.
`config/dufs/assets` replaces dufs's own page with a list or grid of
thumbnails that opens images, video, audio, and text full screen.

`scripts/install_dufs.sh` installs the release binary, which is built
from dufs's lock file. A `cargo install dufs` without `--locked` builds
against `http` 1.6.0 and answers every non-ASCII file name with a 500.

```bash
loginctl enable-linger
systemctl --user enable --now dufs-files
tailscale serve --service=svc:files --https=443 http://127.0.0.1:5055
```

dufs reads `index.html` only at startup, so restart the unit after
changing it. Bump the `?v=` on an asset's link whenever that asset
changes, since dufs tells browsers to cache assets for a year.

## Executor

`svc:executor` runs the self-hosted
[Executor](https://executor.sh/docs/run/self-host) image, which holds
the Gmail and Telegram bot accounts and gives every agent on the tailnet
one MCP endpoint at `https://executor.whydah-hen.ts.net/mcp`. Its
database lives in the Docker volume `executor-data`.

The Gmail account signs in through a Google OAuth web client with the
Gmail API enabled and the redirect URI
`https://executor.whydah-hen.ts.net/api/oauth/callback`. Its ID and
secret go in `~/.config/executor/env`, readable only by you:

```bash
EXECUTOR_OAUTH_GOOGLE_CLIENT_ID=...
EXECUTOR_OAUTH_GOOGLE_CLIENT_SECRET=...
```

```bash
loginctl enable-linger
systemctl --user enable --now executor
tailscale serve --service=svc:executor --https=443 http://127.0.0.1:4400
```

Finish **Set up Executor** at `https://executor.whydah-hen.ts.net` before
granting the Service to anyone else, since the first visitor becomes its
owner. Then connect an agent:

```bash
claude mcp add --transport http executor https://executor.whydah-hen.ts.net/mcp
```

`scripts/install_executor.sh` installs the `executor` CLI at the image's
version. Sign it in for tool calls and for app source and deploys:

```bash
executor login --host https://executor.whydah-hen.ts.net
executor apps login --host https://executor.whydah-hen.ts.net
```

To upgrade, back up the volume, then bump the image tag in
`config/systemd/user/executor.service`, restart the unit, and rerun
`scripts/install_executor.sh`.

## CLIProxyAPI quota

`cliproxy-quota` shows remaining Claude and Codex quota for every account in
`~/.cli-proxy-api`. It requires Python 3.9 or newer and is installed by
`make install` with the other commands in `local/bin`.

```bash
cliproxy-quota
watch -n 60 cliproxy-quota
cliproxy-quota --auth-dir /path/to/credentials --timeout 15
cliproxy-quota --json | jq '.[] | {email, windows}'
cliproxy-quota --no-fable
```

Each account gets remaining-percentage bars and local reset times. Claude
shows five-hour, weekly, and any reported model-specific weekly limits.
`--no-fable` hides the Fable weekly limit.
Codex labels its primary and secondary windows by their actual duration.
`--json` prints the same accounts as a list of objects, with percentages
used and ISO 8601 UTC times.
Missing limits stay unreported, not 100% available. Code-review allowances,
paid credits, and extra usage are not included.

The command only reads credentials and queries provider usage endpoints. It
never refreshes tokens or changes credential files. Disabled accounts are
listed without querying them. Errors affect only that account; the command
exits with status 1 if any account fails or no accounts are found.

Each account's quota is cached in `~/.cache/cliproxy-quota`, readable only
by you, and reused for 5 minutes, marked `as of HH:MM`, so `watch` does not
hit provider rate limits. After a failed request, the account is not
queried again for a minute, or after an HTTP 429 for the provider's
`Retry-After` seconds, between 1 and 60 minutes (5 minutes when it is
missing, a date, or over 9 digits). Changing the credential file, such as
by re-login, ends any wait but a 429.
When a request fails or is waiting, the last cached quota stays on screen
next to the error.

When `~/.cli-proxy-api` is missing or holds no accounts, the command reads
`/quota` from the gateway URL instead, taken from `$ANTHROPIC_BASE_URL` or
`~/.claude/settings-gateway.json`. An explicit `--auth-dir` never falls
back to the gateway.

Output includes account emails and organization names. Keep it private.
Do not commit credential files or live output. If authentication expires,
re-login through CLIProxyAPI and run the command again.

On the proxy host, `cliproxy-quota serve` answers every GET on
`127.0.0.1:8318` with the `--json` output in priority order. Run it as a
service and publish it next to the gateway on the tailnet, so any machine
there reads `/quota` under the gateway URL:

```bash
loginctl enable-linger
systemctl --user enable --now cliproxy-quota
```

The gateway is the Tailscale Service `svc:ai-gateway`, so clients use
`https://ai-gateway.whydah-hen.ts.net` wherever it runs. The tailnet
policy lets `tag:server` devices host it through `autoApprovers`. On the
proxy host, tagged `tag:server`, publish CLIProxyAPI and `/quota` under
it:

```bash
tailscale serve --service=svc:ai-gateway --https=443 http://127.0.0.1:8317
tailscale serve --service=svc:ai-gateway --https=443 --set-path /quota http://127.0.0.1:8318
```

MagicDNS gives a Service's host no record for that Service, so on the
proxy host map the name to the Service's address from the admin console:

```bash
echo '100.77.155.224 ai-gateway.whydah-hen.ts.net' | sudo tee -a /etc/hosts
```

Weekly quota left unused at reset is lost, so `cliproxy-quota prioritize`
gives the Claude account with weekly quota left that resets first
CLIProxyAPI's highest `priority`, and the one that resets last the
lowest, with your own accounts ahead of teammates' as described below. New sessions go to the top account until it hits a limit, then
fall to the next. Running sessions stay on their account. Accounts with
no weekly quota left, or with unknown weekly usage or reset, get
priority 0. It changes priorities through CLIProxyAPI's management API
on `127.0.0.1:8317` with the key in
`~/.config/cliproxyapi/management-key`, and writes an account's priority
only when its value changes.
`cliproxy-quota` then lists each provider's accounts in that order, marked
`priority 1`, `priority 2`, and so on. Run it every 5 minutes:

```bash
systemctl --user enable --now cliproxy-quota-prioritize.timer
```

To keep teammates' quota for them, list your own accounts in
`~/.config/cliproxyapi/own-accounts`, one per line, as `cliproxy-quota`
shows them; case and surrounding spaces are ignored. Every one of your Claude accounts with weekly quota
left, except the paced ones below, then ranks above every other account, still in reset order within
each group. Without the file, every account counts as yours. Teammates'
accounts are still used once all of yours hit a limit, so their quota
can run out.

To save a personal account for use outside the proxy, list it in
`~/.config/cliproxyapi/paced-accounts`, in the same format. A paced
account is on pace while its weekly quota used is no more than the share
of the week elapsed, and falls below teammates once it gets ahead. The
order then becomes:

1. your accounts that are not paced
2. paced accounts on pace
3. teammates' accounts
4. paced accounts ahead of pace

Each group stays in reset order. Without the file, no account is paced.


## T3 Code through CLIProxyAPI

T3 Code starts plain `claude` and `codex`, so it skips the `cc` alias. The
provider launch arguments in `t3/userdata/settings.json.*.template` send
both through the `ai-gateway` CLIProxyAPI: Claude loads
`~/.claude/settings-gateway.json`, and Codex gets a `cliproxy` model
provider that reads its key from `~/.config/cliproxyapi/api-key`.

`make install` copies the template only when T3 has no settings yet, since
T3 writes its own state into that file. On a machine that already has one,
merge the providers in while T3 is stopped:

```bash
t=~/.t3/userdata/settings.json
jq -s '.[0] * .[1]' "$t" t3/userdata/settings.json.linux.template > "$t.new" && mv "$t.new" "$t"
```

## macOS

### iTerm2

* Download iTerm color schemes from https://github.com/mbadolato/iTerm2-Color-Schemes.
* `Iterm2 > Preferences > Profiles > Colors > Load Presets > __Dark Pastel__`.


## Ubuntu 16.04

### Input Method

* Select `fcitx` for `Keyboard input method system` in `Language Support`.
* Logout + login.
* Open fcitx settings and configure as below:

![](.readme/xenial/input_method_001.jpg)
![](.readme/xenial/input_method_002.jpg)
