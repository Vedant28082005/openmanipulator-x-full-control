# OpenManipulator-X digital twin: Tk control panel + MuJoCo viewer.
# Same OS and Python as the machine the project is developed on.
FROM ubuntu:24.04

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      python3 python3-venv python3-tk \
      libgl1 libgl1-mesa-dri libglx-mesa0 libegl1 libglib2.0-0t64 \
      libx11-6 libxrandr2 libxinerama1 libxcursor1 libxi6 \
      fonts-dejavu-core \
 && rm -rf /var/lib/apt/lists/*

# Versions pinned to the ones the project currently runs with.
RUN python3 -m venv /opt/venv \
 && /opt/venv/bin/pip install --no-cache-dir \
      mujoco==3.12.0 numpy==2.5.2 pygame==2.6.1 dynamixel-sdk==4.0.5

WORKDIR /app
COPY Controller/ Controller/
COPY meshes/ meshes/
COPY open_manipulator_x.xml ./

ENV PYTHONUNBUFFERED=1 SDL_AUDIODRIVER=dummy
ENTRYPOINT ["/opt/venv/bin/python", "Controller/digital_twin_gui.py"]
