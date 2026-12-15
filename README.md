# PEXHDCAP60L Linux driver
Reverse-engineered Linux driver for the **StarTech PEXHDCAP60L** capture card. Although this driver was derived from reverse-engineering the **PEXHDCAP60L**, it might also work with the **Micomsoft SC-512N1-L/DVI** or **Yuan SC-512N1-L/DVI**.

So far, this driver has been tested and working with an **NTSC SNES** and a **PAL NES** on **composite video**. **S-video** also works. **Stereo audio** also works. **Component video** is untested.

**VGA** and **DVI** have not yet been successfully implemented.

## Disclaimer
Use at your own risk. This project was *heavily* AI assisted.

## Usage example
This is how I've been testing the driver. Simply do **make** from the driver folder, then:
```
sudo insmod saa7160_core.ko clock=1 clock_pages=0 clock_pw=0 clock_dcs=0 fe=1 fe_gpio=0 fe_msi=1
sudo insmod saa7160_audio.ko apcm=1 atap=1 aiauto=2 acells=1
sudo insmod saa7160_video.ko m1=1 diag=1 i2cw=1 d94pre=1 fe88_late=5 i2cheal=1 jam_watch=1 std_geom=0 dvi_input=1 dvi_level=20 fmt_try=1 geom_live=1 route_verify=1 ameter=1
```

The video driver will take some time to load. After it has finished loading, the capture card should show up in something like **OBS** and its audio device in **ALSA**. So far I have only tested this card with **ffplay** and **OBS**.
