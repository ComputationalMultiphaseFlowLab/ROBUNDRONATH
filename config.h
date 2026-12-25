#define FRAME_HEIGHT 480
#define FRAME_WIDTH 640
#define FRAME_INTERVAL (1000/30)
#define PACK_SIZE 6000 //udp pack size; note that OSX limits < 8100 bytes
#define ENCODE_QUALITY 60
#define HW_VIDEO_BITRATE 5000000 // client.exe with the Pi camera's hardware JPEG: about 18 KB, 4 packs a frame at 30 fps
#define BUF_LEN 65540 // Larger than maximum UDP packet size
