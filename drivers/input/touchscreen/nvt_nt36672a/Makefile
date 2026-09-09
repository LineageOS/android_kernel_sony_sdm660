# Novatek NT36xxx touchscreen
obj-$(CONFIG_TOUCHSCREEN_NT36672) += novatek_nt36xxx.o

novatek_nt36xxx-y := \
	nt36xxx.o \
	nt36xxx_fw_update.o \
	nt36xxx_ext_proc.o

novatek_nt36xxx-$(CONFIG_TOUCHSCREEN_NT36672_MP_TEST) += nt36xxx_mp_ctrlram.o
