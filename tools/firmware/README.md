# Jibot1 STOP/ACK firmware build

`Jibot1-32-stop-ack.hex` was built from the supplied
`Jibot1-32+逆运动学-基础版-250508/Project/Jibot1-32.uvprojx`, Target 1,
with only the changes in `../jibot_stop_ack.patch`.

- Compiler: Keil ARMCC V5.06 update 5, build 528.
- Build: zero errors, zero warnings; code 31,086 bytes, RO data 1,930 bytes.
- HEX SHA256: `CC7C60E9A51A479BA59F7152613C19CBCB5FE1E07D87BC8F79A585D1C47C9CFD`.
- Original E: source is unchanged; compilation used a separate workspace copy.

This image has not been flashed or run on the arm. Confirm the actual board
matches the supplied project before using the project's normal flashing workflow.
The host controller requires the new STOP ACK before sending servo commands.
