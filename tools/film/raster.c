#include <math.h>
#define W 1280
#define H 720
void paint(unsigned char *rgb,float *depth,float *p,int n,int dark){
 for(int k=0;k<n;k++,p+=9){
  float x=p[0],y=p[1],a=p[3]-x,b=p[4]-y,c=p[6]-x,d=p[7]-y;
  float e=p[5]-p[2],f=p[8]-p[2],det=a*d-b*c;
  if(fabs(det)<1e-6)continue;
  float nx=b*f-e*d,ny=e*c-a*f;
  float light=fabs((-.42*nx-.7*ny+.57*det)/sqrt(nx*nx+ny*ny+det*det));
  float v=.46+.54*light;
  int x0=fmax(0,ceil(fmin(x,fmin(p[3],p[6])))),x1=fmin(W-1,fmax(x,fmax(p[3],p[6])));
  int y0=fmax(0,ceil(fmin(y,fmin(p[4],p[7])))),y1=fmin(H-1,fmax(y,fmax(p[4],p[7])));
  for(int j=y0;j<=y1;j++)for(int i=x0;i<=x1;i++){
   float u=((i-x)*d-(j-y)*c)/det,w=((j-y)*a-(i-x)*b)/det;
   if(u<0||w<0||u+w>1)continue;
   int l=j*W+i;
   float z=p[2]+u*e+w*f;
   if(z<=depth[l])continue;
   depth[l]=z;
   rgb[3*l]=v*(dark?65:226);rgb[3*l+1]=v*(dark?115:238);rgb[3*l+2]=v*(dark?150:250);
  }
 }
}
