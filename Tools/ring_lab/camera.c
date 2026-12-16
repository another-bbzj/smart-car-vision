/* Optional host-side renderer. Only the resulting pixels cross the adapter pipe.
 * Compile with -ffp-contract=off to match the NumPy float32 projection. */
#include <math.h>
#include <stdint.h>
#ifdef _WIN32
__declspec(dllexport)
#endif
void project_bgr(const float *forward, const float *right, const uint8_t *valid,
                 const uint8_t *map, int width, int height, float ppm,
                 float x, float y, float c, float s, uint8_t *out)
{
    static const uint8_t blue[3] = {142,74,25};
    for (int i=0; i<640*480; ++i) {
        float u = (x + c*forward[i] - s*right[i])*ppm;
        float v = (y + s*forward[i] + c*right[i])*ppm;
        const uint8_t *color = blue;
        if (valid[i] && u>=0 && v>=0 && u<width-1 && v<height-1)
            color = map + 3*((int)nearbyintf(v)*width + (int)nearbyintf(u));
        out[3*i] = color[0];
        out[3*i+1] = color[1];
        out[3*i+2] = color[2];
    }
}
