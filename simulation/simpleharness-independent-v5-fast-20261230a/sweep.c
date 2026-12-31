// Rigid translation of the nut along the bolt axis. Distances in mm.
// Intersect projected triangles via half-plane clipping. The separation
// function is affine on every overlap polygon, so check its vertices.
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
typedef struct {double x,y,z;} Point;
typedef struct {Point p[3]; double x0,x1,y0,y1,z0,z1,det;} Face;
static double side(Point a,Point b,Point c){
  return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);
}
static Point lerp(Point a,Point b,double f){
  return (Point){a.x+f*(b.x-a.x),a.y+f*(b.y-a.y),a.z+f*(b.z-a.z)};
}
static Face get(Point *p,int64_t *i){
  Point a=p[i[0]],b=p[i[1]],c=p[i[2]];
  double dt=side(a,b,c);if(dt<0){Point t=b;b=c;c=t;dt=-dt;}
  return (Face){{a,b,c},fmin(a.x,fmin(b.x,c.x)),fmax(a.x,fmax(b.x,c.x)),fmin(a.y,fmin(b.y,c.y)),fmax(a.y,fmax(b.y,c.y)),fmin(a.z,fmin(b.z,c.z)),fmax(a.z,fmax(b.z,c.z)),dt};
}
static double pair_max(Face *stud,Face *nut,double best){
  Point p[2][16];int n=3;for(int i=0;i<n;i++)p[0][i]=stud->p[i];
  for(int j=0;j<3;j++){
    Point *src=p[j%2],*q=p[(j+1)%2],a=nut->p[j],b=nut->p[(j+1)%3],x=src[n-1];
    double u=side(a,b,x);int m=0;
    for(int i=0;i<n;i++){
      Point y=src[i];double v=side(a,b,y);
      if((u>0&&v<0)||(u<0&&v>0))q[m++]=lerp(x,y,u/(u-v));
      if(v>=0)q[m++]=y;
      x=y;u=v;
    }
    n=m;if(n==0)return best;
  }
  Point *q=nut->p;
  for(int i=0;i<n;i++){
    Point x=p[1][i];double z=q[0].z+((q[1].z-q[0].z)*side(q[2],q[0],x)+(q[2].z-q[0].z)*side(q[0],q[1],x))/nut->det;
    if(x.z-z>best)best=x.z-z;
  }
  return best;
}
static int cmp(const void *a,const void *b){
  double z=((const Face*)b)->z1-((const Face*)a)->z1;return (z>0)-(z<0);
}
double sweep(Point *a,int64_t *ta,int na,Point *b,int64_t *tb,int nb){
  double best=-1.0,top=-1e6;
  Face *f=malloc(na*sizeof(Face));
  if(!f)return NAN;
  for(int i=0;i<na;i++){f[i]=get(a,ta+3*i);top=fmax(top,f[i].z1);}
  qsort(f,na,sizeof(Face),cmp);
  for(int j=0;j<nb;j++){
    Face n=get(b,tb+3*j);if(n.det<1.e-14||n.z0+best>=top)continue;
    for(int i=0;i<na&&f[i].z1>n.z0+best;i++){
      if(f[i].det<1.e-14||f[i].x1<n.x0||f[i].y1<n.y0||f[i].x0>n.x1||f[i].y0>n.y1)continue;
      best=pair_max(f+i,&n,best);
    }
  }
  free(f);return best;
}
