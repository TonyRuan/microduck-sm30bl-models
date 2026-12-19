// Conservative, per-link AABB culling. No changes to triangle tests.
#include <cmath>
#include <algorithm>
#include <vector>
using namespace std;
struct Bounds{
 double lo[3]={1e8,1e8,1e8}, hi[3]={-1e8,-1e8,-1e8};
 bool overlaps(const Bounds& b)const{
  for(int k=0;k<3;k++) if(lo[k]>b.hi[k]||hi[k]<b.lo[k])return false;
  return true;
 }
};
extern "C" int pairbox(int n,const int* node,const double* mid,const double* half,const double* R,const double* t,const unsigned char* eligible,int *out){
 vector<Bounds> a(n); Bounds joint[16];int count=0;
 for(int j=0;j<n;++j){
  int q=node[j];
  for(int k=0;k<3;k++){
   const double*r=R+q*9+k*3;
   double m=t[3*q+k],h=1.e-8;
   for(int l=0;l<3;l++){
    m+=r[l]*mid[3*j+l];h+=abs(r[l])*half[3*j+l];
   }
   a[j].lo[k]=m-h;a[j].hi[k]=m+h;
   joint[q].lo[k]=min(joint[q].lo[k],m-h);joint[q].hi[k]=max(joint[q].hi[k],m+h);
  }
 }
 int first[16]={},next[1024];
 for(int j=n-1;j>=0;--j){next[j]=first[node[j]];first[node[j]]=j+1;}
 for(int l=0;l<16;l++)for(int r=l+1;r<16;r++){
  if(!first[l]||!first[r])continue;
  int x=first[l]-1,y=first[r]-1;
  if(!eligible[n*min(x,y)+max(x,y)]||!joint[l].overlaps(joint[r]))continue;
  for(int i=x;i>=0;i=next[i]-1)if(a[i].overlaps(joint[r]))
   for(int j=y;j>=0;j=next[j]-1)if(a[i].overlaps(a[j])){
    out[count]=min(i,j);out[n*n+count]=max(i,j);count++;
   }
 }
 return count;
}
