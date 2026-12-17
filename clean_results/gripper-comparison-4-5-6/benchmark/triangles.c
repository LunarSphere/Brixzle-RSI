/* Orthographic, flat-shaded CPU rasterizer for the four-up CAD comparison. */
#include <math.h>
#include <stdint.h>

void draw(int n, int w, int h, const float *p, const int32_t *faces, const uint8_t *rgb,
          float *depth, uint8_t *image) {
    for (int i=0; i<n; i++) {
        const float *a=p+3*faces[3*i], *b=p+3*faces[3*i+1], *c=p+3*faces[3*i+2];
        float x=b[0]-a[0], y=b[1]-a[1], z=b[2]-a[2];
        float u=c[0]-a[0], v=c[1]-a[1], q=c[2]-a[2];
        float det=x*v-y*u;
        if (fabsf(det)<1e-6f) continue;
        float nx=y*q-z*v, ny=z*u-x*q;
        float f=(det<0 ? -1.f:1.f)*(-.37f*nx-.62f*ny+.69f*det)/sqrtf(nx*nx+ny*ny+det*det);
        float shade=.53f+.52f*fmaxf(0,f);
        int l=fmaxf(0,ceilf(fminf(a[0],fminf(b[0],c[0]))));
        int t=fmaxf(0,ceilf(fminf(a[1],fminf(b[1],c[1]))));
        int r=fminf(w-1,floorf(fmaxf(a[0],fmaxf(b[0],c[0]))));
        int bottom=fminf(h-1,floorf(fmaxf(a[1],fmaxf(b[1],c[1]))));
        for (int j=t; j<=bottom; j++) {
            for (int k=l; k<=r; k++) {
                float s=((k-a[0])*v-(j-a[1])*u)/det, h0=((j-a[1])*x-(k-a[0])*y)/det;
                if (s<-.00002f || h0<-.00002f || s+h0>1.00002f) continue;
                float d=a[2]+s*z+h0*q;
                int index=j*w+k;
                if (d<=depth[index]) continue;
                depth[index]=d;
                for (int j0=0; j0<3; j0++)
                    image[index*3+j0]=(uint8_t)fminf(255,shade*rgb[j0]);
            }
        }
    }
}
