TARGET = nfs5proto
OBJS = main.o scene.o assets.o me.o collide.o physics.o orig.o oai.o damage.o ai.o audio.o music.o hud.o fe.o fe_game.o career.o race.o mission.o objects.o factory.o options.o showcase.o chronicle.o tune.o replay.o car3d.o cockpit.o speech.o weather.o movie.o

INCDIR =
CFLAGS = -O2 -G0 -Wall -ffast-math
CXXFLAGS = $(CFLAGS) -fno-exceptions -fno-rtti
ASFLAGS = $(CFLAGS)

LIBDIR =
LDFLAGS =
LIBS = -lpspgu -lpspfpu -lpspaudio -lpspctrl -lpsppower -lpsprtc -lpspdebug -lpspdisplay -lpspge -lme-core -lm

BUILD_PRX = 1
EXTRA_TARGETS = EBOOT.PBP
PSP_LARGE_MEMORY = 1
PSP_EBOOT_TITLE = NFS5 PSP Engine

PSPSDK = $(shell psp-config --pspsdk-path)
include $(PSPSDK)/lib/build.mak
