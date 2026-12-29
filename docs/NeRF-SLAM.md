




/home/behnam/usr/bin/cmake ./thirdparty/gtsam -DGTSAM_BUILD_PYTHON=1 -B build_gtsam
/home/behnam/usr/bin/cmake --build build_gtsam --config RelWithDebInfo -j18



Create the Python 3.8 environment with uv. The shared library and the headers live in the interpreter uv manages, not in `.venv`:

```shell
uv venv --managed-python --python 3.8.20
PY_BASE=$(.venv/bin/python -c "import sys; print(sys.base_prefix)")
```

cmake -DPYTHON_LIBRARY=$PY_BASE/lib/libpython3.8.so \
-DPYTHON_INCLUDE_DIR=$PY_BASE/include/python3.8 \
-DPYTHON_EXECUTABLE=$PWD/.venv/bin/python3



/home/behnam/usr/bin/cmake ./thirdparty/gtsam  -DGTSAM_PYTHON_VERSION=3.8.20 -DGTSAM_BUILD_PYTHON=1 -DPython3_LIBRARY=$PY_BASE/lib/libpython3.8.so \
-DPython3_INCLUDE_DIR=$PY_BASE/include/python3.8 \
-DPython3_EXECUTABLE=$PWD/.venv/bin/python3 -B build_gtsam


cmake -DPython3_EXECUTABLE=/usr/local/bin/python3.8 
DPython3_FIND_STRATEGY=VERSION

$PY_BASE/lib/libpython3.8.so
$PY_BASE/include/python3.8
$PWD/.venv/bin/python3




-DPython3_FIND_STRATEGY=VERSION









git clone https://github.com/gflags/gflags
cd gflags
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON -DCMAKE_INSTALL_PREFIX:PATH=~/usr 
cmake --build build -j8
cmake --install build 



git clone https://github.com/google/glog
cd glog
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON -DCMAKE_INSTALL_PREFIX:PATH=~/usr 
cmake --build build -j8
cmake --install build 


pip list -v


python3 -m pip show pip
