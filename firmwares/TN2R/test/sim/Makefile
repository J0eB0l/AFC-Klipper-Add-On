# Host-side simulator for the TN2R firmware: make && ./sim
SRC = ../../src/tn2r
FW = $(SRC)/json.c $(SRC)/link.c $(SRC)/inputs.c $(SRC)/led.c $(SRC)/proto.c
sim: sim.c $(FW) $(wildcard $(SRC)/*.h) $(wildcard include/*.h include/*/*.h)
	$(CC) -O1 -g -Wall -Wextra -Wno-unused-parameter -Wno-unused-function -Iinclude -I$(SRC) -o $@ sim.c $(FW)
clean:
	rm -f sim
