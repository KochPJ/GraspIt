# The grasp_sampler service: the sampler (sampler/) and its HTTP API (api/), built from this
# directory alone (docker-compose.yml: context ./grasp_sampler). The page is the web service.

# bookworm pinned: the package names below (libicu72) are per Debian release.
FROM python:3.11-slim-bookworm

ENV PYTHONUNBUFFERED=1 \
    # sampler/ and api/ are baked into the image; no __pycache__ written next to them at run time.
    PYTHONDONTWRITEBYTECODE=1 \
    # The container runs as the host user (docker-compose.yml), who has no home in here.
    HOME=/tmp

# scene.py imports pyglet.gl, which loads libGL, GLU and X11 at import time even though no
# window is ever opened here. libicu72 was meant for aspose-3d (.NET), but its .NET Core 3.1 only
# takes ICU 50-70 (and OpenSSL 1.1): USD meshes are converted with pxr instead (api/usd_mesh.py).
RUN apt-get update && apt-get install -y --no-install-recommends \
        libgl1 libglu1-mesa libx11-6 libxext6 libxrender1 libicu72 \
    && rm -rf /var/lib/apt/lists/*

COPY sampler/requirements.txt /tmp/requirements-sampler.txt
COPY requirements.txt /tmp/requirements-api.txt
RUN pip install --no-cache-dir -r /tmp/requirements-sampler.txt -r /tmp/requirements-api.txt

WORKDIR /app
COPY sampler/ /app/sampler/
COPY api/ /app/api/

# The sampler's code is in the image; its working directory - gripper/, assets/, logs/ of this
# service directory - is mounted under /work (docker-compose.yml). /work itself must be writable
# for the host user the container runs as.
ENV GRASP_SAMPLER_DIR=/app/sampler \
    GSW_WORK_DIR=/work
RUN mkdir -p /work && chmod 777 /work
EXPOSE 5050
CMD ["python", "/app/api/server.py", "--host", "0.0.0.0", "--port", "5050"]
