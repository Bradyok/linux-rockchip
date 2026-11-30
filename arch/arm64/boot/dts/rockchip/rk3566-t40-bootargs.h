/* The command line of NovaOS's T40 fixture bsp-6.12.118+-libmali (its boot.img.json cmdline). */
#define NOVA_T40_BOOTARGS "storagemedia=emmc androidboot.storagemedia=emmc console=ttyS2,1500000 earlycon=uart8250,mmio32,0xfe660000 root=PARTUUID=e22b0000-0000-4766-8000-664600003379 rootfstype=btrfs rootwait rw init=/usr/sbin/nova-bringup-init oops=panic panic=10 coherent_pool=1m"
