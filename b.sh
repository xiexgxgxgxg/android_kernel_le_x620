rm -rf out
mkdir out
#make ARCH=arm64 CROSS_COMPILE=$PWD/gcc/bin/aarch64-linux-android- O=out mrproper
make ARCH=arm64 CROSS_COMPILE=~/le/gcc/bin/aarch64-linux-android- O=out S2pro_defconfig
make ARCH=arm64 CROSS_COMPILE=~/le/gcc/bin/aarch64-linux-android- O=out KCFLAGS="-O2" -j$(nproc)
# s2pro_defconfig - bad idea 

# БЕЗ GCC СБОРКА У ТЕБЯ НЕ ПОЙДЁТ, но как ты видишь ты можешь скачать моё шайтан ядро с гитхаба(НЕ ANDROID6) и ссылаться на его gcc 