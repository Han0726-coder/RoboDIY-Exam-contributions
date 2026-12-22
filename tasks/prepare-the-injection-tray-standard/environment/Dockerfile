# Agent container. Platform file: `robodiy sync` keeps it identical to the template; do not edit it in a task.
# The agent kit (./robot, robot_client.py, run_program.py, ./print_check.sh, printer.md) comes from the image; the
# task's own files (instruction.md, api_reference.md, designs/) from workspace/.
FROM robodiy-agent:0.4.0
COPY workspace/ /app/output/
RUN cp -n /opt/robodiy/kit/robot /opt/robodiy/kit/robot_client.py /opt/robodiy/kit/run_program.py \
          /opt/robodiy/kit/print_check.sh /opt/robodiy/kit/printer.md /app/output/ \
    && mkdir -p /app/output/designs && chmod +x /app/output/robot /app/output/print_check.sh
WORKDIR /app/output
