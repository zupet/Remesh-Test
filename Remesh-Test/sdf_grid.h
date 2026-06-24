#pragma once
#include "stdafx.h"
#include "t_vector.h"
#include "t_triangle.h"

/*---------------------------------------------------------------------------
  Simple BVH for nearest-triangle / ray queries on original mesh
---------------------------------------------------------------------------*/
struct BVHNode
{
    float aabbMin[3], aabbMax[3];
    int   left;       // child index, -1 if leaf
    int   right;      // child index, -1 if leaf
    int   triStart;
    int   triCount;
};

class SimpleBVH
{
public:
    struct HitResult
    {
        int   triIndex = -1;
        float t = FLT_MAX;
        float u = 0, v = 0;
    };

    void Build(const std::vector<TTriangle>& tris)
    {
        m_tris = &tris;
        m_indices.resize(tris.size());
        for (int i = 0; i < (int)tris.size(); ++i) m_indices[i] = i;
        m_nodes.clear();
        m_nodes.reserve(tris.size() * 2);
        BuildNode(0, (int)tris.size());
    }

    // Nearest triangle index + distance from point (for SDF)
    int NearestTri(const TVector& p, float& outDist) const
    {
        float best = FLT_MAX;
        int   bestIdx = -1;
        NearestRecurse(0, p, best, bestIdx);
        outDist = best;
        return bestIdx;
    }

    // Ray hit test (for bake / visualisation)
    bool HitTest(const TVector& orig, const TVector& dir, HitResult& res) const
    {
        res.t = FLT_MAX;
        HitRecurse(0, orig, dir, res);
        return res.triIndex >= 0;
    }

private:
    const std::vector<TTriangle>* m_tris = nullptr;
    std::vector<int>              m_indices;
    std::vector<BVHNode>          m_nodes;

    /*--- AABB helpers ---*/
    static void CalcAABB(const std::vector<TTriangle>& tris,
                         const std::vector<int>& idx, int start, int count,
                         float mini[3], float maxi[3])
    {
        mini[0]=mini[1]=mini[2]= FLT_MAX;
        maxi[0]=maxi[1]=maxi[2]=-FLT_MAX;
        for (int i=start; i<start+count; ++i)
        {
            const TTriangle& t = tris[idx[i]];
            for (int ax=0; ax<3; ++ax)
            {
                mini[ax]=min(mini[ax], min(t.pos0[ax], min(t.pos1[ax], t.pos2[ax])));
                maxi[ax]=max(maxi[ax], max(t.pos0[ax], max(t.pos1[ax], t.pos2[ax])));
            }
        }
    }

    static float PointAABBDist2(const TVector& p, const float mini[3], const float maxi[3])
    {
        float d2 = 0;
        for (int ax=0; ax<3; ++ax)
        {
            float v = p[ax];
            if      (v < mini[ax]) d2 += (v-mini[ax])*(v-mini[ax]);
            else if (v > maxi[ax]) d2 += (v-maxi[ax])*(v-maxi[ax]);
        }
        return d2;
    }

    // Point-to-triangle closest distance (squared)
    static float PointTriDist2(const TVector& p, const TTriangle& tri, float& outDist)
    {
        TVector ab = tri.pos1-tri.pos0;
        TVector ac = tri.pos2-tri.pos0;
        TVector ap = p - tri.pos0;

        float d1 = TDot(&ab,&ap);
        float d2 = TDot(&ac,&ap);
        if (d1<=0 && d2<=0){ outDist=TLength(&ap); return outDist*outDist; }

        TVector bp = p - tri.pos1;
        float d3=TDot(&ab,&bp), d4=TDot(&ac,&bp);
        if (d3>=0 && d4<=d3){ TVector diff=p-tri.pos1; outDist=TLength(&diff); return outDist*outDist; }

        float vc=d1*d4-d3*d2;
        if (vc<=0 && d1>=0 && d3<=0)
        {
            float v=d1/(d1-d3);
            TVector closest=tri.pos0+ab*v;
            TVector diff=p-closest;
            outDist=TLength(&diff); return outDist*outDist;
        }

        TVector cp=p-tri.pos2;
        float d5=TDot(&ab,&cp), d6=TDot(&ac,&cp);
        if (d6>=0 && d5<=d6){ TVector diff=p-tri.pos2; outDist=TLength(&diff); return outDist*outDist; }

        float vb=d5*d2-d1*d6;
        if (vb<=0 && d2>=0 && d6<=0)
        {
            float w=d2/(d2-d6);
            TVector closest=tri.pos0+ac*w;
            TVector diff=p-closest;
            outDist=TLength(&diff); return outDist*outDist;
        }

        float va=d3*d6-d5*d4;
        if (va<=0 && (d4-d3)>=0 && (d5-d6)>=0)
        {
            float w=(d4-d3)/((d4-d3)+(d5-d6));
            TVector edge=tri.pos2-tri.pos1;
            TVector closest=tri.pos1+edge*w;
            TVector diff=p-closest;
            outDist=TLength(&diff); return outDist*outDist;
        }

        float denom=1.0f/(va+vb+vc);
        float v=vb*denom, w=vc*denom;
        TVector closest=tri.pos0+ab*v+ac*w;
        TVector diff=p-closest;
        outDist=TLength(&diff);
        return outDist*outDist;
    }

    /*--- Build ---*/
    int BuildNode(int start, int count)
    {
        int nodeIdx = (int)m_nodes.size();
        m_nodes.push_back(BVHNode());
        BVHNode& node = m_nodes[nodeIdx];
        CalcAABB(*m_tris, m_indices, start, count, node.aabbMin, node.aabbMax);
        node.triStart = start;
        node.triCount = count;
        node.left = node.right = -1;

        if (count <= 4) return nodeIdx; // leaf

        // Split on longest axis at centroid median
        int axis = 0;
        float extents[3] = {
            node.aabbMax[0]-node.aabbMin[0],
            node.aabbMax[1]-node.aabbMin[1],
            node.aabbMax[2]-node.aabbMin[2] };
        if (extents[1]>extents[axis]) axis=1;
        if (extents[2]>extents[axis]) axis=2;

        float mid = (node.aabbMin[axis]+node.aabbMax[axis])*0.5f;
        int   pivot = start;
        for (int i=start; i<start+count; ++i)
        {
            const TTriangle& t = (*m_tris)[m_indices[i]];
            float c = (t.pos0[axis]+t.pos1[axis]+t.pos2[axis])/3.0f;
            if (c < mid) std::swap(m_indices[i], m_indices[pivot++]);
        }
        if (pivot==start || pivot==start+count) pivot = start+count/2;

        // Re-fetch node ref (vector may reallocate during recursion)
        int leftChild  = BuildNode(start,        pivot-start);
        int rightChild = BuildNode(pivot, start+count-pivot);
        m_nodes[nodeIdx].left  = leftChild;
        m_nodes[nodeIdx].right = rightChild;
        m_nodes[nodeIdx].triCount = 0; // not a leaf
        return nodeIdx;
    }

    /*--- Nearest point query ---*/
    void NearestRecurse(int nodeIdx, const TVector& p, float& best, int& bestIdx) const
    {
        const BVHNode& node = m_nodes[nodeIdx];
        if (PointAABBDist2(p, node.aabbMin, node.aabbMax) >= best*best) return;

        if (node.triCount > 0) // leaf
        {
            for (int i=node.triStart; i<node.triStart+node.triCount; ++i)
            {
                float d;
                PointTriDist2(p, (*m_tris)[m_indices[i]], d);
                if (d < best){ best=d; bestIdx=m_indices[i]; }
            }
            return;
        }
        NearestRecurse(node.left,  p, best, bestIdx);
        NearestRecurse(node.right, p, best, bestIdx);
    }

    /*--- Ray hit query ---*/
    bool RayAABB(const TVector& orig, const TVector& dir,
                 const float mini[3], const float maxi[3], float& tMin) const
    {
        tMin = 0; float tMax = FLT_MAX;
        for (int ax=0; ax<3; ++ax)
        {
            if (fabsf(dir[ax]) < 1e-8f)
            {
                if (orig[ax] < mini[ax] || orig[ax] > maxi[ax]) return false;
            }
            else
            {
                float t1=(mini[ax]-orig[ax])/dir[ax];
                float t2=(maxi[ax]-orig[ax])/dir[ax];
                if (t1>t2) std::swap(t1,t2);
                tMin=max(tMin,t1); tMax=min(tMax,t2);
                if (tMin>tMax) return false;
            }
        }
        return true;
    }

    void HitRecurse(int nodeIdx, const TVector& orig, const TVector& dir, HitResult& res) const
    {
        const BVHNode& node = m_nodes[nodeIdx];
        float tBox;
        if (!RayAABB(orig, dir, node.aabbMin, node.aabbMax, tBox)) return;
        if (tBox >= res.t) return;

        if (node.triCount > 0) // leaf
        {
            for (int i=node.triStart; i<node.triStart+node.triCount; ++i)
            {
                TTriangle::HitResult hr;
                if ((*m_tris)[m_indices[i]].HitTest(orig, dir, &hr) && hr.t < res.t)
                {
                    res.t=hr.t; res.u=hr.u; res.v=hr.v; res.triIndex=m_indices[i];
                }
            }
            return;
        }
        HitRecurse(node.left,  orig, dir, res);
        HitRecurse(node.right, orig, dir, res);
    }
};

/*---------------------------------------------------------------------------
  Voxel SDF Grid
---------------------------------------------------------------------------*/
struct SDFGrid
{
    int     nx, ny, nz;
    float   voxelSize;
    TVector origin;
    std::vector<float> data; // positive = outside, negative = inside

    void Init(const TVector& bmin, const TVector& bmax, int resolution)
    {
        TVector size = bmax - bmin;
        float   maxExtent = max(size.x, max(size.y, size.z));
        voxelSize = maxExtent / (float)resolution;

        // Pad by 2 voxels
        origin = bmin - TVector(voxelSize*2, voxelSize*2, voxelSize*2);
        nx = (int)(size.x/voxelSize) + 5;
        ny = (int)(size.y/voxelSize) + 5;
        nz = (int)(size.z/voxelSize) + 5;

        data.assign(nx*ny*nz, FLT_MAX);
    }

    float& At(int x, int y, int z)       { return data[z*ny*nx + y*nx + x]; }
    float  At(int x, int y, int z) const { return data[z*ny*nx + y*nx + x]; }

    TVector VoxelCenter(int x, int y, int z) const
    {
        return origin + TVector(
            (x+0.5f)*voxelSize,
            (y+0.5f)*voxelSize,
            (z+0.5f)*voxelSize);
    }

    // Compute SDF using the BVH. Normals used for sign.
    void Compute(const SimpleBVH& bvh,
                 const std::vector<TTriangle>& tris,
                 const std::vector<TVector>&   triNormals) // face normals
    {
        for (int z=0; z<nz; ++z)
        for (int y=0; y<ny; ++y)
        for (int x=0; x<nx; ++x)
        {
            TVector p  = VoxelCenter(x,y,z);
            float   dist = FLT_MAX;
            int     triIdx = bvh.NearestTri(p, dist);

            if (triIdx < 0) { At(x,y,z)=dist; continue; }

            // Sign: if (p - nearestPoint) . faceNormal > 0 → outside
            const TVector& fn = triNormals[triIdx];
            TVector toP = p - tris[triIdx].pos0; // approximate: use v0 as base
            float   sign = TDot(&toP, &fn) >= 0 ? 1.0f : -1.0f;
            At(x,y,z) = sign * dist;
        }
    }
};
