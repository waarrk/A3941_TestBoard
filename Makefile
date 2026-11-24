.PHONY: all test cmdvel flash-test flash-cmdvel host-test clean

all: test cmdvel

test:
	$(MAKE) -C FW/a3941_testboard

cmdvel:
	$(MAKE) -C FW/a3941_cmdvel

flash-test:
	$(MAKE) -C FW/a3941_testboard flash

flash-cmdvel:
	$(MAKE) -C FW/a3941_cmdvel flash

host-test:
	$(MAKE) -C FW/a3941_cmdvel host-test

clean:
	$(MAKE) -C FW/a3941_testboard clean
	$(MAKE) -C FW/a3941_cmdvel clean
