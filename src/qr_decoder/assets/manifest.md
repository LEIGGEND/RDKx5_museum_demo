# QR test assets

Generated QR images for `/root/robot_ws/src/qr_decoder`.

| File | Payload | Meaning |
|---|---|---|
| `qr_1_clockwise.png` | `1` | numeric odd example, clockwise in legacy qrcode_qr logic |
| `qr_2_counterclockwise.png` | `2` | numeric even example, counter-clockwise in legacy qrcode_qr logic |
| `qr_3_clockwise.png` | `3` | numeric odd example |
| `qr_4_counterclockwise.png` | `4` | numeric even example |
| `qr_front.png` | `Front` | historical qr_decoder log payload |
| `qr_back.png` | `Back` | historical qr_decoder log payload |

`qr_decoder` itself publishes the raw payload text to `/sign`; it does not interpret payload meaning.
