#!/usr/bin/env python3
import argparse
import sys

import carla


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify CARLA Python API connectivity.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)

    server_version = client.get_server_version()
    client_version = client.get_client_version()
    world = client.get_world()
    settings = world.get_settings()
    map_name = world.get_map().name
    actors = world.get_actors()

    print(f"Connected to CARLA at {args.host}:{args.port}")
    print(f"Server version: {server_version}")
    print(f"Client version: {client_version}")
    print(f"Map: {map_name}")
    print(f"Synchronous mode: {settings.synchronous_mode}")
    print(f"Actor count: {len(actors)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
