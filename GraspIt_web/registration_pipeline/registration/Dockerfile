FROM lihualiu/sam-6d:1.0

ENV PATH="/opt/conda/bin:${PATH}"

RUN apt update && \
    apt install -y --no-install-recommends wget && \
    rm -rf /var/lib/apt/lists/*

RUN conda run -n sam6d python -m pip install open3d

WORKDIR /workspace