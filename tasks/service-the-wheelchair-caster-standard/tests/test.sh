#!/bin/bash
# Verifier entry point. Platform file. Judges the live episode's record; writes /logs/verifier/reward.json.
exec /opt/conda/envs/behavior/bin/python /opt/robodiy/runtime/grade_live.py --tests /tests --logs /logs/verifier
