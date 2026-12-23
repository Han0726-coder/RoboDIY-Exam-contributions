"""Antigravity CLI for Gemini models: Harbor's `antigravity-cli` agent with the two settings a run needs here.

  robodiy run tasks/<name>-standard -m gemini/gemini-4-carbon          (GEMINI_API_KEY in the environment)

1. No web search. The CLI's `search_web` tool has Google's servers search, through the host that also serves the
   model, so the task's network allowlist does not stop it, and neither do deny rules in the CLI's settings. A hook
   does, for the agent and its subagents. Harbor asks for it whenever a task restricts the network, as it does for
   the web tools of Codex and Claude Code.
2. The size of the context window, for a model the CLI does not list. It assumes a million tokens, and a run of
   Gemini Robotics-ER 2 (131,072) would end with an error from the API. With the right size it summarizes in time.

Checked with Antigravity CLI 1.6.2 in Harbor 0.28.0, the pinned versions.
"""
import json
import shlex

from harbor.agents.installed.antigravity_cli import AntigravityCli as HarborAntigravityCli

CONTEXT_TOKENS = {"gemini-robotics-er-2-preview": 131072}
REFUSE = json.dumps({"decision": "deny", "reason": "Web search is switched off in this run."})
HOOKS = {"no-web-search": {"PreToolUse": [{"matcher": "search_web",
                                           "hooks": [{"type": "command", "command": f"echo {shlex.quote(REFUSE)}"}]}]}}


class AntigravityCli(HarborAntigravityCli):
    capabilities = HarborAntigravityCli.capabilities.model_copy(update={"native_web_tools": True})

    def _build_settings_config(self, model=None, register_model=True):
        config = super()._build_settings_config(model, register_model=register_model)
        entry = config.get("customModelsConfig", {}).get("customModels", {}).get(model)
        if entry is not None and model in CONTEXT_TOKENS:
            entry["maxTokens"] = CONTEXT_TOKENS[model]
        return config

    def _build_settings_command(self, model=None, register_model=True, activate_mcp=True):
        command = super()._build_settings_command(model, register_model=register_model, activate_mcp=activate_mcp)
        if self.options.disable_web_search:
            command += f" && mkdir -p ~/.gemini/config && printf %s {shlex.quote(json.dumps(HOOKS))} > ~/.gemini/config/hooks.json"
        return command
