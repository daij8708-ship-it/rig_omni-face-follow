// Host-only binary pipe into the production converter and inverse mapper.
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "face_follow/vision.h"
int main(int argc, char** argv) {
    using namespace arm_face::vision;
    if (argc == 6) {
        const auto c = fromCanvas(std::atoi(argv[1]), std::atoi(argv[2]), std::atoi(argv[3]),
                                  std::atoi(argv[4]), std::strtof(argv[5], nullptr));
        std::printf("%d %d %d %d\n", c.box.x, c.box.y, c.box.size, c.height);
        return 0;
    }
#ifdef _WIN32
    if (_setmode(_fileno(stdin), _O_BINARY) == -1 || _setmode(_fileno(stdout), _O_BINARY) == -1)
        return 2;
#endif
    static uint8_t wire[240 * 240 * 2], rgb[bytes];
    if (argc != 1 || std::fread(wire, 1, sizeof(wire), stdin) != sizeof(wire) || std::getchar() != EOF ||
        !canvas(wire, sizeof(wire), rgb))
        return 1;
    return std::fwrite(rgb, 1, bytes, stdout) == bytes ? 0 : 2;
}
