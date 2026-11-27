#!/usr/bin/env bash
# Tes tanpa hardware: logika firmware (C++), cek kompilasi sketch dgn stub, smoke run, tes Python + e2e Due tiruan.
set -e
cd "$(dirname "$0")"; mkdir -p build
g++ -std=gnu++11 -Wall -Wextra -o build/host_test tests/host_test.cpp && ./build/host_test
g++ -std=gnu++11 -Wall -Wextra -Itests/stubs -Ifirmware/due_robot -o build/test_wheels tests/test_wheels.cpp && ./build/test_wheels
g++ -std=gnu++11 -Wall -Wextra -Itests/stubs -Ifirmware/due_robot -x c++ firmware/due_robot/due_robot.ino \
    -x c++ tests/stubs/stub_impl.cpp tests/stubs/smoke_main.cpp -o build/smoke && ./build/smoke && echo "firmware compile+smoke OK"
python3 tests/test_python.py
