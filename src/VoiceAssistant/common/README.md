# Shared settings for the Robofriend ESP32 devices

`robofriend_secrets.h` holds the WiFi network, the address of the computer that runs the voice assistant (the hub) and the access token. Both firmwares include it:

- `../S3BoxPTT` (push-to-talk device). It still accepts its old `include/secrets.h` if this file does not exist.
- `../PathFollower` (the robot)

Create it once:

```
cp robofriend_secrets.h.example robofriend_secrets.h
```

Then edit the values. The file is ignored by git.

`SERVER_TOKEN` must match `REMOTE_TOKEN` in `../AIHub/robofriend/settings.py`.
