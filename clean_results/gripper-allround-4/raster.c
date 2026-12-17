/* Orthographic, flat-shaded Z-buffer for the CAD evidence. No graphics context. */
#include <math.h>
#include <stdint.h>
void render(int w,int h,uint8_t *rgb,float *z,int n,double *ts,double *cs){
    for(int i=0;i<n;i++){
        double *t=ts+i*9;
        int xmin=fmax(0,floor(fmin(t[0],fmin(t[3],t[6])))),xmax=fmin(w-1,ceil(fmax(t[0],fmax(t[3],t[6]))));
        int ymin=fmax(0,floor(fmin(t[1],fmin(t[4],t[7])))),ymax=fmin(h-1,ceil(fmax(t[1],fmax(t[4],t[7]))));
        double x1=t[3]-t[0],x2=t[6]-t[0],y1=t[4]-t[1],y2=t[7]-t[1],det=x1*y2-y1*x2;
        if(fabs(det)<1e-5)continue;
        for(int y=ymin;y<=ymax;y++)for(int x=xmin;x<=xmax;x++){
            double a=((x-t[0])*y2-(y-t[1])*x2)/det;
            double b=((y-t[1])*x1-(x-t[0])*y1)/det;
            if(a>=0&&b>=0&&a+b<=1){
                int j=y*w+x;
                double depth=t[2]+a*(t[5]-t[2])+b*(t[8]-t[2]);
                if(depth>z[j]){
                    z[j]=depth;
                    for(int c=0;c<3;c++)rgb[3*j+c]=fmin(255,cs[i*3+c]);
                }
            }
        }
    }
}
