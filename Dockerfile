FROM debian:bookworm-slim AS build

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git ca-certificates \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
COPY CMakeLists.txt ./
COPY include/ include/
COPY src/ src/
COPY app/ app/

RUN cmake -S . -B build -DBUILD_TESTING=OFF \
    && cmake --build build --parallel --target robot_simulator_server

FROM debian:bookworm-slim

RUN apt-get update && apt-get install -y --no-install-recommends \
    libstdc++6 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY --from=build /src/build/robot_simulator_server ./robot_simulator_server
COPY frontend/ ./frontend/

CMD ["./robot_simulator_server"]
