# Simulator: PX4 v1.18.0 and Gazebo Harmonic from PX4's own image, pinned by digest.
FROM px4io/px4-sitl-gazebo:v1.18.0@sha256:3b8c020d54dc23f508e90ba39566611a2606138aface2a6404991648382e1a52
RUN apt-get update && apt-get install -y --no-install-recommends python3 python3-pytest xvfb mesa-utils libgl1-mesa-dri \
 && rm -rf /var/lib/apt/lists/*
RUN apt-get update && apt-get install -y --no-install-recommends python3-numpy && rm -rf /var/lib/apt/lists/*
ENV PYTHONPATH=/buzz PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
WORKDIR /root
# The repository is always mounted at /buzz, so script changes need no rebuild.
ENTRYPOINT ["bash", "/buzz/docker/sim/entrypoint.sh"]
CMD ["sim"]
