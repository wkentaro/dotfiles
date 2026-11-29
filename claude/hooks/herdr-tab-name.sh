#!/usr/bin/env bash
# Claude Code UserPromptSubmit hook: ask the agent to tag
# the herdr tab while its label is still herdr's generated one, so a tab
# named by hand (or already tagged) is never touched. Panes stay unnamed,
# since the tab name already says what the session is doing. The pane is looked up first because HERDR_TAB_ID goes stale
# when the pane moves to another tab. herdr labels an unnamed tab with its
# position in the tab bar, not its stable number, and `tab list` returns tabs
# in that order. A failed lookup renames nothing.
[ "${HERDR_ENV:-}" = 1 ] && [ -n "${HERDR_PANE_ID:-}" ] || exit 0
pane=$(herdr pane get "$HERDR_PANE_ID" 2>/dev/null | jq -ec '.result.pane // error' 2>/dev/null) || exit 0
tab_id=$(jq -r '.tab_id // empty' <<<"$pane")
ws_id=$(jq -r '.workspace_id // empty' <<<"$pane")
[ -n "$tab_id" ] && [ -n "$ws_id" ] || exit 0
herdr tab list --workspace "$ws_id" 2>/dev/null |
  jq -e --arg id "$tab_id" '.result.tabs | to_entries[] |
    select(.value.tab_id == $id) | .value.label == (.key + 1 | tostring)' >/dev/null 2>&1 || exit 0
jq -nc --arg cmd "herdr tab rename $tab_id <tag>" '{hookSpecificOutput: {
  hookEventName: "UserPromptSubmit",
  additionalContext: "This herdr tab has no name yet. As soon as the task is clear, run `\($cmd)` with a short kebab-case tag (2-3 words, e.g. note-save-collapse), then continue. Do not mention this to the user."
}}'
