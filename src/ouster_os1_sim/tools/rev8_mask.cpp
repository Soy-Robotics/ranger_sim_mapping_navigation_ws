#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
using namespace std;
struct P{
 float x,y,z;
 float operator[](int i)const{return i==0?x:(i==1?y:z);}
 P operator-(P p)const{return {x-p.x,y-p.y,z-p.z};}
 P cross(P b)const{return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
 float dot(P b)const{return x*b.x+y*b.y+z*b.z;}
};
struct T{P v[3];};
vector<T> mesh;
struct Box{
 float low[3]={9,9,9},high[3]={-9,-9,-9};
 int start,end,axis;Box *left=nullptr,*right=nullptr;
 Box(int a,int b):start(a),end(b){
  for(int i=a;i<b;i++)for(P p:mesh[i].v)for(int k=0;k<3;++k){
    low[k]=min(low[k],p[k]);high[k]=max(high[k],p[k]);
  }
  if(b-a>12){
    axis=0;for(int k=1;k<3;k++)if(high[k]-low[k]>high[axis]-low[axis])axis=k;
    int m=(a+b)/2;
    nth_element(mesh.begin()+a,mesh.begin()+m,mesh.begin()+b,[this](const T& A,const T&B){return A.v[0][axis]<B.v[0][axis];});
    left=new Box(a,m);right=new Box(m,b);
  }
 }
 void cast(P d,float& best)const{
  float n=0,f=best;
  for(int k=0;k<3;k++){
    if(abs(d[k])<1.e-8){if(low[k]>0||high[k]<0)return;continue;}
    float x=low[k]/d[k],y=high[k]/d[k];
    n=max(n,min(x,y));f=min(f,max(x,y));if(f<n)return;
  }
  if(left){left->cast(d,best);right->cast(d,best);return;}
  for(int i=start;i<end;i++){
   auto v=mesh[i].v;auto a=v[1]-v[0], b=v[2]-v[0],q=d.cross(b),s=P{}-v[0];
   float t=a.dot(q);if(abs(t)<1e-15)continue;
   float u=q.dot(s)/t;if(u<0||u>1)continue;
   P r=s.cross(a);float h=d.dot(r)/t;if(h<0||u+h>1)continue;
   float w=b.dot(r)/t;if(w>0)best=min(w,best);
  }
 }
};
int main(int argc,char **argv){
 if(argc!=4)return 1;
 auto f=fopen(argv[1],"rb");if(!f)return 2;fseek(f,80,SEEK_SET);
 unsigned cnt;fread(&cnt,4,1,f);
 for(unsigned i=0;i<cnt;i++){
  fseek(f,12,SEEK_CUR);T t;if(!fread(&t,36,1,f))return 3;fseek(f,2,SEEK_CUR);
  for(P &p:t.v)p={.20688f-p.x,-p.y,p.z-.3117079f-.038195f};
  mesh.push_back(t);
 }
 fclose(f);
 Box tree(0,mesh.size());
 auto csv=fopen(argv[2],"w"), xyz=fopen(argv[3],"wb");if(!csv||!xyz)return 4;
 fprintf(csv,"ring,column,distance_m\n");int hits=0,out=0;
 for(int i=0;i<128;i++)for(int j=0;j<1024;j++){
  double phi=(22.-44.*i/127)*3.141592653589793/180,az=-2*3.141592653589793*j/1024;
  P d={float(cos(phi)*cos(az)),float(cos(phi)*sin(az)),float(sin(phi))};
  float w=1;tree.cast(d,w);
  if(w<1){fprintf(csv,"%d,%d,%.8f\n",i,j,w);++hits;if(w>=.30)++out;
    P p{w*d.x,w*d.y,w*d.z};fwrite(&p,12,1,xyz);}
 }
 fclose(csv);fclose(xyz);
 printf("%d hits (%d >= 30cm)\n",hits,out);
}