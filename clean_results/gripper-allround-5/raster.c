/* Orthographic depth rasterizer for G5 CAD and contact replay. */
#include <math.h>
#include <stdint.h>
void paint(unsigned char *dst, float *z, int w, int h, float *v, int n, int *f, int colour) {
    for (int i=0;i<n;i++){
        float *a=v+3*f[3*i],*b=v+3*f[3*i+1],*c=v+3*f[3*i+2];
        float x=b[0]-a[0],y=b[1]-a[1],u=c[0]-a[0],r=c[1]-a[1];
        float det=x*r-y*u;
        if(fabs(det)<0.0001f) continue;
        int lo=fmax(0,floor(fmin(a[0],fmin(b[0],c[0])))),hi=fmin(w-1,ceil(fmax(a[0],fmax(b[0],c[0]))));
        int bot=fmax(0,floor(fmin(a[1],fmin(b[1],c[1])))),top=fmin(h-1,ceil(fmax(a[1],fmax(b[1],c[1]))));
        float dz=b[2]-a[2],dw=c[2]-a[2],nx=y*dw-dz*r,ny=dz*u-x*dw;
        float lum=.56+.44*fabs((-.35*nx-.65*ny+.675*det)/sqrtf(nx*nx+ny*ny+det*det));
        for(int py=bot;py<=top;py++)for(int px=lo;px<=hi;px++){
            float X=px-a[0],Y=py-a[1];
            float k=(r*X-u*Y)/det,l=(x*Y-y*X)/det;
            if(k<-.0001||l<-.0001||k+l>1.0001) continue;
            float depth=a[2]+k*dz+l*dw;
            int p=py*w+px;
            if(depth<=z[p]) continue;
            z[p]=depth;
            for(int j=0;j<3;j++) dst[3*p+j]=lum*((colour>>(16-8*j))&255);
        }
    }
}
