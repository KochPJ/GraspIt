# The robot_spheres service: cuRobo's robot configs and their collision spheres for the page's sphere
# editor (api/), built from this directory alone (docker-compose.yml: context ./robot_spheres). The
# page is the web service.

FROM python:3.11-slim-bookworm

ENV PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    # The container runs as the host user (docker-compose.yml), who has no home in here.
    HOME=/tmp

COPY requirements.txt /tmp/requirements.txt
RUN pip install --no-cache-dir -r /tmp/requirements.txt

WORKDIR /app
COPY api/ /app/api/

# cuRobo's content directory (configs/robot, assets), graspsim's cuRobo configs and the backups are
# mounted there (docker-compose.yml).
ENV CUROBO_CONTENT_DIR=/curobo \
    GRASPSIM_CONFIGS_DIR=/graspsim/robot_configs/curobo \
    SPHERES_BACKUP_DIR=/backups
EXPOSE 5070
CMD ["python", "/app/api/server.py", "--host", "0.0.0.0", "--port", "5070"]
