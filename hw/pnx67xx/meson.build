pnx_ss = ss.source_set()
pnx_ss.add(files(
  'pnx67xx_regs.c', 'pnx67xx_cam.c',
  'pnx67xx_intc.c',
  'pnx67xx_timers.c',
  'pnx67xx_gpio.c',
  'pnx67xx_i2c.c',
  'pnx67xx_nfi.c', 'pnx67xx_romhle.c', 'pnx67xx_vde.c', 'pnx67xx_viren.c', 'pnx67xx_adc.c', 'pnx67xx_aes.c', 'pnx67xx_sim.c', 'pnx67xx_kbs.c',
))
system_ss.add_all(when: 'CONFIG_PNX6710', if_true: pnx_ss)
