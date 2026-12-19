#include <Accelerate/Accelerate.h>
extern "C" int solve(int n,int k,long *cols,int *rows,double *vals,double *X) {
 SparseAttributes_t attrs={};attrs.triangle=SparseLowerTriangle;attrs.kind=SparseSymmetric;
 SparseMatrix_Double A={{n,n,cols,rows,attrs,1},vals};
 auto L=SparseFactor(SparseFactorizationCholesky,A);
 auto s=L.status;
 if(s==SparseStatusOK) {
  DenseMatrix_Double B={n,k,n,{},X};
  SparseSolve(L,B);
 }
 SparseCleanup(L);
 return s;
}
