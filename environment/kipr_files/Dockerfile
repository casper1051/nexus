# Use Debian Trixie to match your robot's environment
FROM debian:trixie

RUN apt-get update && apt-get install -y \
    crossbuild-essential-arm64 \
    g++-aarch64-linux-gnu \
    libx11-dev \
    zlib1g-dev \
    && rm -rf /var/lib/apt/lists/*

RUN ln -sf /usr/bin/aarch64-linux-gnu-as /usr/lib/gcc/aarch64-linux-gnu/14/as && \
    ln -sf /usr/bin/aarch64-linux-gnu-ld /usr/lib/gcc/aarch64-linux-gnu/14/ld

RUN mkdir -p /usr/include/kipr

COPY libkipr.so /usr/lib/aarch64-linux-gnu/
COPY include_kipr/ /usr/include/kipr/

RUN ln -s /usr/lib/aarch64-linux-gnu/libkipr.so /usr/lib/libkipr.so

ENV CC=aarch64-linux-gnu-gcc \
    CXX=aarch64-linux-gnu-g++