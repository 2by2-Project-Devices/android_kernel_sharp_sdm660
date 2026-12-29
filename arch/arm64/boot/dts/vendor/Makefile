vendor := $(srctree)/$(src)

ifeq ($(CONFIG_ARCH_DIAVOLO),y)
	subdir-y += sharp
else
ifneq "$(wildcard $(vendor)/qcom)" ""
	subdir-y += qcom
endif
endif
