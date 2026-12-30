FROM mcr.microsoft.com/devcontainers/python:3.13-bookworm

COPY --from=ghcr.io/astral-sh/uv:0.14.0 /uv /uvx /usr/local/bin/

# Shared libraries needed by the OpenCascade / VTK wheels behind build123d, and
# by gmsh (second line). calculix-ccx is the finite element solver.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        libfontconfig1 libgl1 libx11-6 libxext6 libxrender1 \
        libglu1-mesa libxcursor1 libxft2 libxinerama1 \
        calculix-ccx \
    && rm -rf /var/lib/apt/lists/*
