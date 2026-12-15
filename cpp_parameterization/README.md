# Building and Testing

To build this C++ project, you will have to download and use the [compiled Drake binaries](https://github.com/RobotLocomotion/drake/releases) or [compile Drake from source](https://drake.mit.edu/from_source.html).
But it's worth it for the major speedups!

**You need Drake v1.60.0 or newer.** Our extension module and `pydrake` must be
built with the same binding framework. We use `nanobind`, and earlier binary
releases of Drake were built with `pybind11`.

It's hard for me to test this on other setups, so if you get any sort of compilation errors, please let me know!

*You can also use the [Docker image](https://hub.docker.com/repository/docker/cohnt/constrained-bimanual-planning-example/general) instead of installing and building everything locally.*
See the [docker/README.md](../docker/README.md) for instructions.

Otherwise, the instructions below show how to build and test locally.

## Prerequisites

Drake doesn't ship nanobind's headers or its CMake package, so you need to
install [`nanobind`](https://nanobind.readthedocs.io/) yourself:
```
pip install nanobind==3.1.0
```
This is the version Drake v1.60.0 was built against. For a different version of
Drake, look for `drake_NANOBIND_VERSION` in
`lib/cmake/drake/drake-config.cmake` in your Drake installation.
`cpp/CMakeLists.txt` takes the other compatibility settings from Drake. If
something doesn't match, you'll see
`base type "drake::solvers::Constraint" not known to nanobind` at import time.

If you built this project before it switched to `nanobind`, delete the old
module first, or Python will keep loading it instead of the new one:
```
rm -f python/iiwa_ik/_iiwa_ik.cpython-*.so
```

You also need CMake 3.26 or newer (for the `Development.SABIModule` component)
and Eigen's development headers (`libeigen3-dev` on Debian/Ubuntu).

It's essential that your `PYTHONPATH` points to the Python bindings associated with the Drake installation you're compiling your C++ against.
(Otherwise, you'll get an ABI mismatch, and none of the code will work.)
The easiest way to avoid this is to simply prepend your local Drake installation to the `PYTHONPATH`, ensuring Python sees them first, with
```
export PYTHONPATH=/path/to/drake/installation/lib/python3.12/site-packages:$PYTHONPATH
```
(Make sure to replace `3.12` with the Python version you are using.)

There are some additional python packages you'll need to install with pip if you don't have them already:
```
pip install nanobind==3.1.0 numpy tqdm matplotlib networkx ipywidgets jupyter scipy pyyaml pydot;
```

## Basic Build
These commands build the project with default settings.

```bash
export DRAKE_INSTALL_DIR=/path/to/drake/installation;
cmake -S . -B build -DCMAKE_PREFIX_PATH=$DRAKE_INSTALL_DIR;
cmake --build build --target _iiwa_ik -j$(nproc);
python3 test/test.py;
```

## Optimized Build

These commands enable compiler optimizations for maximum speed, while remaining safe with AddressSanitizer and Eigen alignment.

```bash
export DRAKE_INSTALL_DIR=/path/to/drake/installation;
cmake -S . -B build -DCMAKE_PREFIX_PATH=$DRAKE_INSTALL_DIR \
  -DCMAKE_C_FLAGS="-g -O3 -flto -fstack-protector-strong -D_FORTIFY_SOURCE=2 \
    -ffast-math -fno-math-errno -funroll-loops -finline-small-functions \
    -fprefetch-loop-arrays -fstrict-aliasing" \
  -DCMAKE_CXX_FLAGS="-g -O3 -flto -fstack-protector-strong -D_FORTIFY_SOURCE=2 \
    -ffast-math -fno-math-errno -funroll-loops -finline-small-functions \
    -fprefetch-loop-arrays -fstrict-aliasing -DEIGEN_NO_DEBUG -DEIGEN_VECTORIZE" \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo;
cmake --build build --target _iiwa_ik -j$(nproc);
python3 test/test.py;
```

**Warning:** `-ffast-math` is potentially dangerous, but I haven't experienced any issues with it.

**Warning:** Do not use `-march=native here` -- it can cause errors related to Eigen allocation and the Python bindings.

# A Complete Build-and-Run Recipe

This assumes you have just cloned the repository, you have an appropriate Drake installation, and are starting at the root directory.
```
# Create a virtual environment
python3 -m venv venv;
source venv/bin/activate;

# Indicate the Drake installation path
export DRAKE_INSTALL_DIR=/path/to/drake/installation;

# Install remaining Python dependencies
pip install nanobind==3.1.0 numpy tqdm matplotlib networkx ipywidgets jupyter scipy pyyaml pydot;

# Build the C++ project. (You can switch in the optimized build steps.)
cd cpp_parameterization;
cmake -S . -B build -DCMAKE_PREFIX_PATH=$DRAKE_INSTALL_DIR;
cmake --build build --target _iiwa_ik -j$(nproc);

# Point your PYTHONPATH to the correct build.
export PYTHONPATH=$DRAKE_INSTALL_DIR/lib/python3.12/site-packages:$PYTHONPATH;

# Quick test for ABI compatibility
python3 test/test.py;
cd ..

# Launch the jupyter notebook.
jupyter notebook;
```
From here, you just open `notebooks/main_cpp.ipynb` and all code should run.