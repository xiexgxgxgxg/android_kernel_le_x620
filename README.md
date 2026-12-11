# LeEco X620 Linux 3.18.140 kernel

Install this kernel at `kernel/leeco/mt6797` in the Android 11 [X620 build](https://github.com/xiexgxgxgxg/android_device_leeco-le_x620/tree/lineage-18.1). The device branch selects `S2pro_defconfig` and appends the `S7_3g` DTB to the compressed arm64 kernel for the boot image. The historical upstream Linux build and licensing notes remain in [README](README) and [COPYING](COPYING).

This branch adapts the MediaTek 3.18 vendor kernel to the X620 Android 11 userspace. It carries display and camera ABI support, Netfilter targets used by Android tethering and the framebuffer backlight trigger used by offline charging. GNSS acquisition and cellular behavior remain under validation.

Thanks to **isix101** for publishing the original X620 MT6797 kernel and the later Android 8 work-in-progress used as the vendor baseline. Thanks to **graineeg** and the contributors in the X620 test-kernel history for an additional reference, and to **LeEco, MediaTek, the Linux kernel community and the Linux stable maintainers** for the original platform and Linux 3.18 base. [Vendor kernel baseline](https://github.com/isix101/android_kernel_le_x620_mt6797) · [Reference kernel](https://github.com/graineeg/android_kernel_le_x620-test_mt6797) · [Linux 3.18 stable tree](https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/log/?h=v3.18.140)
