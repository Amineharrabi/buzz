# Station layer: mapping, exploration and the phone server. Needs no ROS: it only talks over the radio link.
FROM ubuntu:24.04 AS build
RUN apt-get update && apt-get install -y --no-install-recommends g++ python3-dev python3-pybind11 pybind11-dev liboctomap-dev protobuf-compiler \
 && rm -rf /var/lib/apt/lists/*
COPY station/mapping/octo.cpp station/exploring/views.cpp /src/
RUN mkdir -p /opt/buzz_station && g++ -O3 -std=c++20 -shared -fPIC -Wall -Wextra $(python3 -m pybind11 --includes) /src/octo.cpp \
      -o /opt/buzz_station/buzz_octomap$(python3-config --extension-suffix) -loctomap -loctomath \
 && g++ -O3 -std=c++20 -shared -fPIC -Wall -Wextra $(python3 -m pybind11 --includes) /src/views.cpp -o /opt/buzz_station/buzz_views$(python3-config --extension-suffix)
COPY interfaces/link.proto interfaces/chest.proto /src/
RUN protoc -I/src --python_out=/opt/buzz_station /src/link.proto /src/chest.proto

# The phone page, compiled and tested.
FROM node:22-alpine@sha256:83d923b3c7447fd998cbada9d918d67f64efc7375a104f4ce681f0e8cd496400 AS ui
WORKDIR /ui
COPY ui/package.json ui/package-lock.json ./
RUN npm ci --ignore-scripts --no-audit --no-fund
COPY ui .
RUN npm run build && npm test

FROM ubuntu:24.04 AS station
RUN apt-get update && apt-get install -y --no-install-recommends python3 python3-numpy python3-scipy python3-protobuf python3-pytest liboctomap1.9t64 \
      python3-aiohttp python3-cryptography python3-segno \
 && rm -rf /var/lib/apt/lists/*
COPY --from=build /opt/buzz_station /opt/buzz_station
COPY --from=ui /ui/dist /opt/buzz_ui
ENV PYTHONPATH=/opt/buzz_station:/buzz PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
WORKDIR /buzz
COPY station /buzz/station
ENTRYPOINT ["python3"]
CMD ["-m", "station.serve"]

# The fast tier of the simulator: the station plus the drone's own pilot code. Not part of the product.
FROM build AS fast-build
COPY onboard/buzz_core /src/buzz_core
COPY sim/fastsim/pilot.cpp /src/
RUN mkdir -p /opt/buzz_fast && g++ -O3 -std=c++20 -shared -fPIC -Wall -Wextra $(python3 -m pybind11 --includes) -I/src/buzz_core/include \
      /src/pilot.cpp /src/buzz_core/src/*.cpp -o /opt/buzz_fast/buzz_fast$(python3-config --extension-suffix)

FROM station AS fast
RUN apt-get update && apt-get install -y --no-install-recommends python3-pil && rm -rf /var/lib/apt/lists/*
COPY --from=fast-build /opt/buzz_fast /opt/buzz_fast
ENV PYTHONPATH=/opt/buzz_station:/opt/buzz_fast:/buzz
