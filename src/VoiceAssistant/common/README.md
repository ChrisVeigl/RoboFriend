# Shared settings for the Robofriend devices and the hub

`robofriend_secrets.h` is the one place for the addresses and credentials of your network: the WiFi network, the address of the computer that runs the voice assistant (the hub), the access token, the address of the robot's Raspberry Pi and the password for firmware updates. These read it:

- `../S3BoxPTT` (push-to-talk device). It still accepts its old `include/secrets.h` if this file does not exist.
- `../PathFollower` (the robot); its `ota_upload.py` takes `OTA_PASSWORD` from it.
- `../AIHub` (the hub): `SERVER_TOKEN` becomes its `REMOTE_TOKEN`, and `ROBOT_PI_HOST` the address of the Pi. It reads only `#define NAME "value"` lines. Without the file it uses the values in `robofriend/settings.py`.

Create it once:

```
cp robofriend_secrets.h.example robofriend_secrets.h
```

Then edit the values. The file is ignored by git.

Restart the hub after changing it. The firmwares need a new build and upload.
