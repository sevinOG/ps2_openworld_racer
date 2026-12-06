# PS2 Open-World Racer — Grok starter
# Compile with ./scripts/build.sh (Docker + h4570/tyra)

TARGET      := racer.elf
ENGINEDIR   := vendor/tyra/engine

SRCDIR      := src
INCDIR      := inc
BUILDDIR    := obj
TARGETDIR   := bin
RESDIR      := res
SRCEXT      := cpp
VSMEXT      := vsm
VCLEXT      := vcl
VCLPPEXT    := vclpp
DEPEXT      := d
OBJEXT      := o

# Test/profile variants: EXTRA_CFLAGS=-DRACER_TEST_SCOOP (see scripts/build-variant.sh)
CFLAGS      := -D_EE -Wall -O3 $(EXTRA_CFLAGS)
LIB         := -ltyra -lmc
LIBDIRS     := -L$(ENGINEDIR)/bin
INC         := -I$(INCDIR) -I$(ENGINEDIR)/inc
INCDEP      := -I$(INCDIR) -I$(ENGINEDIR)/inc

include vendor/tyra/Makefile.base

clean-engine:
	cd $(ENGINEDIR) && $(MAKE) cleaner

build-engine:
	cd $(ENGINEDIR) && $(MAKE)
