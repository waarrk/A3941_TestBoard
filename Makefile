.PHONY: all test cmdvel flash-test flash-cmdvel monitor step sine stop duty drive plot host-test clean

all: test cmdvel

test:
	$(MAKE) -C FW/a3941_testboard

cmdvel:
	$(MAKE) -C FW/a3941_cmdvel

flash-test:
	$(MAKE) -C FW/a3941_testboard flash

flash-cmdvel:
	$(MAKE) -C FW/a3941_cmdvel flash

monitor:
	$(MAKE) -C FW/a3941_testboard monitor

step:
	$(MAKE) -C FW/a3941_testboard step

sine:
	$(MAKE) -C FW/a3941_testboard sine

stop:
	$(MAKE) -C FW/a3941_testboard stop

duty:
	$(MAKE) -C FW/a3941_testboard duty M=$(M) DUTY=$(DUTY)

drive:
	$(MAKE) -C FW/a3941_cmdvel drive PORT=$(PORT)

plot:
	$(MAKE) -C FW/a3941_cmdvel plot PORT=$(PORT)

host-test:
	$(MAKE) -C FW/a3941_cmdvel host-test

clean:
	$(MAKE) -C FW/a3941_testboard clean
	$(MAKE) -C FW/a3941_cmdvel clean
