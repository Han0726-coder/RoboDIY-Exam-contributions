# Robot service sidecar. Platform file. The simulator image plus this task's scene code (task/) and the seed of its
# episode (task/episode.json: the public seed here; the maintainers' hidden overlay replaces it).
FROM robodiy-isaac51:0.4.0
COPY task/ /opt/robodiy/task/
RUN chmod -R a+rX /opt/robodiy/task && mkdir -p /data
