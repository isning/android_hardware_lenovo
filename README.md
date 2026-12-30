# Hardware support for Lenovo devices

Open-source mainline hardware adaptation components for Lenovo devices:

- `bluetooth`: AIDL Bluetooth HCI HAL over Linux `HCI_CHANNEL_USER` and `rfkill`.
- `camera` / `libcamera`: AIDL Camera Provider V3 HAL backed by `libcamera` simple pipeline and software ISP converter (`qcom-camss`).
- `hexagonrpcd`: Qualcomm FastRPC rootpd/sensorspd filesystem daemon for ADSP and SLPI/SDSP.
- `sensors/libsensors_libssc`: Qualcomm SSC/QRTR sensor backend for the mainline AIDL Sensors HAL.
- `v4l2_codec2`: V4L2 Codec2 video decoder/encoder HAL for Qualcomm Venus.
