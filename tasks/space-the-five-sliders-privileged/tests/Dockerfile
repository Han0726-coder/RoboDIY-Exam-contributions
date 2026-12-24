# Verifier container. Platform file. It judges the episode record that Harbor collected from the robot service (never
# from the agent's container) with verify.py; episode.json holds the seed of this task's episode. No GPU.
FROM robodiy-isaac51:0.4.0
COPY . /tests/
RUN chmod 755 /tests/test.sh && chmod -R go-rwx /tests && chmod go+x /tests && mkdir -p /logs/verifier
