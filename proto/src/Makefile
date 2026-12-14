TARGET = nfs5proto
OBJS = main.o scene.o assets.o me.o collide.o physics.o orig.o oai.o damage.o ai.o audio.o music.o hud.o fe.o fe_game.o career.o race.o mission.o objects.o factory.o options.o showcase.o chronicle.o tune.o replay.o car3d.o cockpit.o speech.o weather.o movie.o

INCDIR =
CFLAGS = -O2 -G0 -Wall -ffast-math
# release build (make RELEASE=1): no debug overlay, debug keys or screenshots
ifeq ($(RELEASE),1)
CFLAGS += -DNFS5_RELEASE
endif
CXXFLAGS = $(CFLAGS) -fno-exceptions -fno-rtti
ASFLAGS = $(CFLAGS)

LIBDIR =
LDFLAGS =
LIBS = -lpspgu -lpspfpu -lpsputility -lpspaudio -lpspctrl -lpsppower -lpsprtc -lpspdebug -lpspdisplay -lpspge -lme-core -lm

BUILD_PRX = 1
EXTRA_TARGETS = EBOOT.PBP
PSP_LARGE_MEMORY = 1
PSP_EBOOT_TITLE = Need for Speed Porsche Unleashed PSP v0.1
XMB = $(wildcard ../../pics/xmb/ICON0.PNG)
ifneq ($(XMB),)
PSP_EBOOT_ICON = ../../pics/xmb/ICON0.PNG
PSP_EBOOT_PIC0 = ../../pics/xmb/PIC0.PNG
PSP_EBOOT_PIC1 = ../../pics/xmb/PIC1.PNG
endif

PSPSDK = $(shell psp-config --pspsdk-path)
include $(PSPSDK)/lib/build.mak
