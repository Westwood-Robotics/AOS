## LCM Multicast startup commands
    echo nvidia | sudo -S ifconfig eth0 multicast
    echo nvidia | sudo -S route add -net 224.0.0.0 netmask 240.0.0.0 dev eth0
