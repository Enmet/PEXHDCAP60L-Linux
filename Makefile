KDIR ?= /lib/modules/$(shell uname -r)/build

STRICT ?= 0
ifeq ($(STRICT),1)
ccflags-y += -DSAA7160_STRICT
endif
ccflags-y += -Wall

obj-m += saa7160_core.o
obj-m += saa7160_video.o
obj-m += saa7160_audio.o

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
