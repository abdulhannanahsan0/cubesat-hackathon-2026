# Host build of the flight HK scheduler + simulated subsystems.
HK  := ../../CubeSat_Fixed/OBC_Firmware/main/hk
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -I$(HK)

hk_host_sim: hk_host_sim.c $(HK)/hk_sched.c $(HK)/hk_sched.h $(HK)/hk_param_db.h
	$(CC) $(CFLAGS) -o $@ hk_host_sim.c $(HK)/hk_sched.c -lm

run: hk_host_sim
	./hk_host_sim scenario.txt ../results/run

clean:
	rm -f hk_host_sim
.PHONY: run clean
