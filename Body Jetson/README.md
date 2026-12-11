# Body Jetson Documentation 0.4.0

## What's New?
1. Updated navigation module with 3 modes: Normal, Global, Moveto
2. Optimized ROS2 communication framework

## update ZED SDK
Before updating the software on body jetson, please update ZED SDK by running:
```bash
cd ~/THEMIS/THEMIS
chmod +x ZED_SDK_Tegra_L4T36.4_v5.1.2.zstd.run
./ZED_SDK_Tegra_L4T36.4_v5.1.2.zstd.run
```

## update the packages
you can simply copy all files in Body_Jetson/ to the home folder of body jetson,then update by running:
```bash
cd ~/THEMIS/THEMIS/scripts
chmod +x setup.sh
./setup.sh
```


