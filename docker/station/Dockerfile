# Station layer: mapping and, later, exploration and the phone server. Needs no ROS: it only talks over the radio link.
FROM ubuntu:24.04 AS build
RUN apt-get update && apt-get install -y --no-install-recommends g++ python3-dev python3-pybind11 pybind11-dev liboctomap-dev protobuf-compiler \
 && rm -rf /var/lib/apt/lists/*
COPY station/mapping/octo.cpp /src/
RUN mkdir -p /opt/buzz_station && g++ -O3 -std=c++20 -shared -fPIC -Wall -Wextra $(python3 -m pybind11 --includes) /src/octo.cpp \
      -o /opt/buzz_station/buzz_octomap$(python3-config --extension-suffix) -loctomap -loctomath
COPY interfaces/link.proto /src/
RUN protoc -I/src --python_out=/opt/buzz_station /src/link.proto

FROM ubuntu:24.04 AS station
RUN apt-get update && apt-get install -y --no-install-recommends python3 python3-numpy python3-scipy python3-protobuf python3-pytest liboctomap1.9t64 \
 && rm -rf /var/lib/apt/lists/*
COPY --from=build /opt/buzz_station /opt/buzz_station
ENV PYTHONPATH=/opt/buzz_station:/buzz PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
WORKDIR /buzz
COPY station /buzz/station
ENTRYPOINT ["python3"]
CMD ["-m", "station.serve"]
