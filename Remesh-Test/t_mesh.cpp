#include "stdafx.h"
#include "t_aabb.h"
#include "t_triangle.h"

int g_test       = 0;
int g_normalMiss = 0;
int g_edgeMiss   = 0;

/*---------------------------------------------------------------------------*/
static float CalcDistance(const TVector& a, const TVector& b, const TVector& orig, float* u)
{
    TVector d = b - a;
    *u = ((orig.x-a.x)*d.x + (orig.y-a.y)*d.y + (orig.z-a.z)*d.z)
       / (d.x*d.x + d.y*d.y + d.z*d.z);

    if (0 < (*u) && (*u) < 1)
    {
        TVector p = a + d*(*u);
        return TLength(&(orig - p));
    }
    else
    {
        *u = 0;
        return TLength(&(orig - a));
    }
}

/*---------------------------------------------------------------------------*/
TAABB::TAABB()                              { ResetAABB(); }
TAABB::TAABB(const float* mini, const float* maxi)
{
    minimum[0]=mini[0]; minimum[1]=mini[1]; minimum[2]=mini[2];
    maximum[0]=maxi[0]; maximum[1]=maxi[1]; maximum[2]=maxi[2];
}

void TAABB::ResetAABB()
{
    minimum[0]=minimum[1]=minimum[2]= FLT_MAX;
    maximum[0]=maximum[1]=maximum[2]=-FLT_MAX;
}

void TAABB::AddPoint(const float* p)
{
    minimum[0]=min(minimum[0],p[0]); minimum[1]=min(minimum[1],p[1]); minimum[2]=min(minimum[2],p[2]);
    maximum[0]=max(maximum[0],p[0]); maximum[1]=max(maximum[1],p[1]); maximum[2]=max(maximum[2],p[2]);
}

void TAABB::AddAABB(const TAABB& aabb)  { AddPoint(aabb.minimum); AddPoint(aabb.maximum); }

TAABB TAABB::SplitLeft (int n, float split) const { TVector t(maximum); t[n]=split; return TAABB(minimum,t); }
TAABB TAABB::SplitRight(int n, float split) const { TVector t(minimum); t[n]=split; return TAABB(t,maximum); }

bool TAABB::IntersectTest(const TAABB& aabb) const
{
    if(aabb.maximum[0]<minimum[0]||maximum[0]<aabb.minimum[0]) return false;
    if(aabb.maximum[1]<minimum[1]||maximum[1]<aabb.minimum[1]) return false;
    if(aabb.maximum[2]<minimum[2]||maximum[2]<aabb.minimum[2]) return false;
    return true;
}

bool TAABB::HitTest(const float* orig, const float* dir, HitResult* result) const
{
    float mini[3]={ minimum[0]-orig[0], minimum[1]-orig[1], minimum[2]-orig[2] };
    float maxi[3]={ maximum[0]-orig[0], maximum[1]-orig[1], maximum[2]-orig[2] };
    return HitTest(dir, mini, maxi, result);
}

bool TAABB::HitTest(const float* dir, const float* mini, const float* maxi, HitResult* result) const
{
    float dist = FLT_MAX;
    float delta;
    for (int axis=0; axis<3; ++axis)
    {
        int a=(axis+1)%3, b=(axis+2)%3;
        if (dir[axis] != 0)
        {
            delta = mini[axis]/dir[axis];
            if (delta>0 && delta<dist
                && mini[a]<=dir[a]*delta && dir[a]*delta<=maxi[a]
                && mini[b]<=dir[b]*delta && dir[b]*delta<=maxi[b])
                dist = min(dist, delta);

            delta = maxi[axis]/dir[axis];
            if (delta>0 && delta<dist
                && mini[a]<=dir[a]*delta && dir[a]*delta<=maxi[a]
                && mini[b]<=dir[b]*delta && dir[b]*delta<=maxi[b])
                dist = min(dist, delta);
        }
    }
    if (dist != FLT_MAX) { result->t = dist; return true; }
    return false;
}

TAABB TAABB::operator+(const float* pos0) const
{
    TAABB aabb(minimum, maximum);
    aabb.minimum[0]+=pos0[0]; aabb.minimum[1]+=pos0[1]; aabb.minimum[2]+=pos0[2];
    aabb.maximum[0]+=pos0[0]; aabb.maximum[1]+=pos0[1]; aabb.maximum[2]+=pos0[2];
    return aabb;
}

TVector TAABB::CalcCenter() const  { return (TVector(maximum)+TVector(minimum))/2; }
float   TAABB::CalcRadius() const  { return TLength(&TVector(maximum[0]-minimum[0],maximum[1]-minimum[1],maximum[2]-minimum[2])); }
TVector TAABB::CalcSize()   const  { return TVector(maximum)-TVector(minimum); }
float   TAABB::CalcArea()   const  { TVector s=CalcSize(); return (s.x*s.y+s.y*s.z+s.z*s.x)*2; }

/*---------------------------------------------------------------------------*/
TTriangle::TTriangle(const TVector& p0, const TVector& p1, const TVector& p2)
    : pos0(p0), pos1(p1), pos2(p2) {}

TAABB TTriangle::GetAABB() const
{
    TAABB aabb;
    aabb.AddPoint(pos0); aabb.AddPoint(pos1); aabb.AddPoint(pos2);
    return aabb;
}

bool TTriangle::IntersectTest(const TAABB& aabb) const
{
    ++g_test;
    TVector pA[8]={
        TVector(aabb.minimum[0],aabb.minimum[1],aabb.minimum[2]),
        TVector(aabb.minimum[0],aabb.minimum[1],aabb.maximum[2]),
        TVector(aabb.minimum[0],aabb.maximum[1],aabb.minimum[2]),
        TVector(aabb.minimum[0],aabb.maximum[1],aabb.maximum[2]),
        TVector(aabb.maximum[0],aabb.minimum[1],aabb.minimum[2]),
        TVector(aabb.maximum[0],aabb.minimum[1],aabb.maximum[2]),
        TVector(aabb.maximum[0],aabb.maximum[1],aabb.minimum[2]),
        TVector(aabb.maximum[0],aabb.maximum[1],aabb.maximum[2]) };
    TVector pT[3]={ pos0, pos1, pos2 };

    TVector e1=pos1-pos0, e2=pos2-pos0, normal;
    TCross(&normal, &e1, &e2);

    float minA=FLT_MAX, maxA=-FLT_MAX;
    for(int k=0;k<8;++k){ float d=TDot(&normal,&pA[k]); minA=min(minA,d); maxA=max(maxA,d); }
    float pTri=TDot(&normal,&pT[0]);
    if(pTri<minA||maxA<pTri){ ++g_normalMiss; return false; }

    TVector axis[3]={ TVector(1,0,0),TVector(0,1,0),TVector(0,0,1) };
    TVector edge[3]={ e1, e2, pos1-pos2 };
    for(int i=0;i<3;++i) for(int j=0;j<3;++j)
    {
        TVector cross; TCross(&cross,&axis[i],&edge[j]);
        float minA2=FLT_MAX,maxA2=-FLT_MAX,minT=FLT_MAX,maxT=-FLT_MAX;
        for(int k=0;k<8;++k){ float d=TDot(&cross,&pA[k]); minA2=min(minA2,d); maxA2=max(maxA2,d); }
        for(int k=0;k<3;++k){ float d=TDot(&cross,&pT[k]); minT=min(minT,d);   maxT=max(maxT,d);   }
        if(maxT<minA2||maxA2<minT){ ++g_edgeMiss; return false; }
    }
    return true;
}

bool TTriangle::HitTest(const TVector& orig, const TVector& dir, HitResult* result) const
{
    return HitTest(pos0, pos1, pos2, orig, dir, result);
}

bool TTriangle::HitTest(const TVector& orig, const TVector& dir, const TVector& scale, HitResult* result) const
{
    return HitTest(pos0*scale, pos1*scale, pos2*scale, orig, dir, result);
}

bool TTriangle::HitTest(const TVector& p0, const TVector& p1, const TVector& p2,
                        const TVector& orig, const TVector& dir, HitResult* result) const
{
    int u,v,w;
    TVector edge1=p1-p0, edge2=p2-p0, normal;
    TCross(&normal, &edge1, &edge2);

    if(abs(normal.x)<abs(normal.y)){
        if(abs(normal.z)<abs(normal.x)){ u=0;v=2;w=1; }
        else{ u=(abs(normal.z)<abs(normal.y))?0:0; v=(abs(normal.z)<abs(normal.y))?2:1; w=(abs(normal.z)<abs(normal.y))?1:2; }
    } else {
        if(abs(normal.z)<abs(normal.y)){ u=1;v=2;w=0; }
        else{ u=(abs(normal.z)<abs(normal.x))?1:0; v=(abs(normal.z)<abs(normal.x))?2:1; w=(abs(normal.z)<abs(normal.x))?0:2; }
    }

    float sign=1.0f;
    for(int i=0;i<w;++i) sign*=-1.0f;

    float nw=normal[w];
    float nu=normal[u]/nw, nv=normal[v]/nw;
    float pu=p0[u], pv=p0[v];
    float np=(nu*pu+nv*pv+p0[w]);
    float e0u=sign*edge1[u]/nw, e0v=sign*edge1[v]/nw;
    float e1u=sign*edge2[u]/nw, e1v=sign*edge2[v]/nw;

    w=w; u=(w==0)?1:0; v=(w==2)?1:2;

    float ou=orig[u],ov=orig[v],ow=orig[w];
    float du=dir[u], dv=dir[v], dw=dir[w];
    float dett=np-(ou*nu+ov*nv+ow);
    float det=du*nu+dv*nv+dw;
    float Du=du*dett-(pu-ou)*det;
    float Dv=dv*dett-(pv-ov)*det;
    float detu=(e1v*Du-e1u*Dv);
    float detv=(e0u*Dv-e0v*Du);
    float tmp=det-detu-detv;
    if(tmp*detu>0 && tmp*detv>0 && detv*detu>0)
    {
        float rdet=1/det;
        result->t=dett*rdet;
        result->u=detu*rdet;
        result->v=detv*rdet;
        return result->t>0;
    }
    return false;
}

bool TTriangle::OcclusionTest(const TVector& orig, const TVector& dir) const
{
    HitResult result;
    return HitTest(orig, dir, &result);
}

bool TTriangle::NearestTest(const TVector& orig, float radius, HitResult* result) const
{
    float u0,u1,u2;
    float d0=::CalcDistance(pos0,pos1,orig,&u0);
    float d1=::CalcDistance(pos1,pos2,orig,&u1);
    float d2=::CalcDistance(pos2,pos0,orig,&u2);

    float best=FLT_MAX; result->t=FLT_MAX;
    if(d0<best && d0<radius){ best=d0; result->t=d0; result->u=u0; result->v=0; }
    if(d1<best && d1<radius){ best=d1; result->t=d1; result->u=u1; result->v=0; }
    if(d2<best && d2<radius){ best=d2; result->t=d2; result->u=u2; result->v=0; }
    return best<FLT_MAX;
}
