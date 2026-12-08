// Regenerate with Zig 0.14.1 using tools/learned/build-temporal-field.sh.
// NCHW convolution with replicate padding on the 49 x 101 wall-height grid.
// A JS reference accumulates one double-precision product into an FP32
// destination at each tap. Keep that rounding order in scalar and SIMD builds.
enum { H = 49, W = 101, P = H * W, MAX_C = 12, MAX_K = 5 };
static float input[MAX_C*P], output[MAX_C*P];
static double kernel[MAX_C*MAX_C*MAX_K*MAX_K], biases[MAX_C];
float *input_ptr(void){return input;}
float *output_ptr(void){return output;}
double *kernel_ptr(void){return kernel;}
double *bias_ptr(void){return biases;}
static int bounded(int i,int n){return i<0?0:i>=n?n-1:i;}
void field_conv(int nc,int ic,int kz,int kx,int dz,int dx){
 for(int o=0;o<nc;o++){
  float *dest=output+o*P;
  for(int t=0;t<P;t++)dest[t]=(float)biases[o];
  for(int c=0;c<ic;c++)for(int i=0;i<kz;i++)for(int j=0;j<kx;j++){
   const double w=kernel[((o*ic+c)*kz+i)*kx+j];
   const int sx=(j-kx/2)*dx, sy=(i-kz/2)*dz;
   const int lo=sx<0?-sx:0,hi=sx>0?W-sx:W;
   for(int y=0;y<H;y++){
    const float *row=input+(c*H+bounded(y+sy,H))*W;
    float *q=dest+y*W;
    for(int x=0;x<lo;x++)q[x]=(float)((double)q[x]+w*(double)row[0]);
    for(int x=lo;x<hi;x++)q[x]=(float)((double)q[x]+w*(double)row[x+sx]);
    for(int x=hi;x<W;x++)q[x]=(float)((double)q[x]+w*(double)row[W-1]);
   }
  }
 }
}
