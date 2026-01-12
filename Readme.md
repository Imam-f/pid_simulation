mkdir -b build
cd build
cmake ..
make -j4

sudo apt install libglfw3-dev



set(HELLOIMGUI_DOWNLOAD_FREETYPE_IF_NEEDED ON)
$(SolutionDir)\$(Configuration)\$(SolutionName).exe
