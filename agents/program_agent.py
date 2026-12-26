"""The program agent: runs a fixed program `run(api)` against the robot of a Harbor trial, in place of a model. The gate
uses it for the controls, and `robodiy grade` for any program (a reference solution on more seeds, a baseline).

  ROBODIY_PROGRAM=controls/stock_only.py [ROBODIY_PROGRAM_DESIGNS=controls/designs] \
      harbor run -p <task folder> -a agents.program_agent:ProgramAgent     (from the repository root)

The program and its designs are copied into the agent's container (/app/output/_program/, /app/output/designs/) and run
with the kit's run_program.py, which finishes the episode (--finish) when the program returns.
"""
import os
from pathlib import Path

from harbor.agents.base import BaseAgent
from harbor.environments.base import BaseEnvironment
from harbor.models.agent.context import AgentContext


class ProgramAgent(BaseAgent):
    @staticmethod
    def name() -> str:
        return "robodiy-program"

    def version(self) -> str:
        return "0.2.0"

    async def setup(self, environment: BaseEnvironment) -> None:
        pass

    async def run(self, instruction: str, environment: BaseEnvironment, context: AgentContext) -> None:
        prog = Path(os.environ["ROBODIY_PROGRAM"])
        await environment.exec(command="mkdir -p /app/output/_program /app/output/designs", timeout_sec=60)
        await environment.upload_file(prog, "/app/output/_program/program.py")
        designs = os.environ.get("ROBODIY_PROGRAM_DESIGNS")
        if designs and Path(designs).is_dir():
            await environment.upload_dir(designs, "/app/output/designs")
        res = await environment.exec(
            command="cd /app/output && python3 run_program.py _program/program.py --designs /app/output/designs --finish",
            timeout_sec=7200)
        (Path(self.logs_dir) / "program.log").write_text(
            f"exit code {res.return_code}\n--- stdout\n{res.stdout or ''}\n--- stderr\n{res.stderr or ''}")
