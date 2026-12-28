BASE ?= $(CURDIR)
INC  ?= $(BASE)/refs/ipu4p-3alib/usr/include
LIB  ?= $(BASE)/lib
KINC ?= $(BASE)/kbuild-test/include

PW_CFLAGS := $(shell pkg-config --cflags libpipewire-0.3)
PW_LIBS   := $(shell pkg-config --libs libpipewire-0.3)

CFLAGS := -O3 -march=native -Wall -Wextra -Wno-unused-parameter -Wno-missing-braces \
          -I$(KINC) \
          -I$(INC) -I$(INC)/ia_imaging -I$(INC)/ia_camera -I$(INC)/libipu \
          $(PW_CFLAGS)

LDFLAGS := -L$(LIB) -Wl,--disable-new-dtags -Wl,-rpath,$(LIB) \
           -lia_camera -lipu4p -lia_isp_bxt -lia_aiq -lia_aiqb_parser -lia_nvm -lia_mkn \
           -lia_exc -lia_cmc_parser -lia_coordinate -lia_dvs -lia_ltm -lia_bcomp \
           -lbroxton_ia_pal -lia_log $(PW_LIBS) -lm -lpthread

.PHONY: all clean tools

all: $(BASE)/bin/sp7-camd

$(BASE)/bin/sp7-camd: $(BASE)/src/sp7-camd.c
	@mkdir -p $(BASE)/bin
	gcc $(CFLAGS) -o $@ $< $(LDFLAGS)

tools: $(BASE)/tools/sp7_live_psys

$(BASE)/tools/sp7_live_psys: $(BASE)/tools/sp7_live_psys.c
	gcc -O3 -march=native -Wall -Wextra -Wno-unused-parameter -Wno-missing-braces \
	    -I$(KINC) -I$(INC) -I$(INC)/ia_imaging -I$(INC)/ia_camera -I$(INC)/libipu \
	    -o $@ $< \
	    -L$(LIB) -Wl,--disable-new-dtags -Wl,-rpath,$(LIB) \
	    -lia_camera -lipu4p -lia_isp_bxt -lia_aiq -lia_aiqb_parser -lia_nvm -lia_mkn \
	    -lia_exc -lia_cmc_parser -lia_coordinate -lia_dvs -lia_ltm -lia_bcomp \
	    -lbroxton_ia_pal -lia_log -lm -lpthread

clean:
	rm -f $(BASE)/bin/sp7-camd $(BASE)/tools/sp7_live_psys
