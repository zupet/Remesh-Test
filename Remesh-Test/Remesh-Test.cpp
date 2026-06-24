#include "stdafx.h"
#include "t_vector.h"
#include "t_aabb.h"
#include "t_triangle.h"
#include "sdf_grid.h"

/*---------------------------------------------------------------------------*/
LRESULT CALLBACK WndProc(HWND, UINT, WPARAM, LPARAM);
void LoadBunny();
void SetBitmapSize(int width, int height);
void BuildBVH();
void GenerateSDF(int resolution);
void RenderSDFSlice();
void RenderBVHRays();

/*---------------------------------------------------------------------------*/
struct TriangleNormal { TVector n0, n1, n2; };

std::vector<TTriangle>      g_triangleList;
std::vector<TriangleNormal> g_normalList;
std::vector<TVector>        g_faceNormals; // per-triangle face normal (for SDF sign)

SimpleBVH  g_bvh;
SDFGrid    g_sdf;

int                 g_width  = 0;
int                 g_height = 0;
BYTE                g_bitmapInfoBuffer[sizeof(BITMAPINFOHEADER) + sizeof(RGBQUAD)*256];
BITMAPINFO*         g_bitmapInfo = (BITMAPINFO*)g_bitmapInfoBuffer;
std::vector<BYTE>   g_bitmap;

// What to show in the window
enum RenderMode { RM_SDF_SLICE, RM_BVH_RAYS };
RenderMode g_renderMode = RM_SDF_SLICE;

/*---------------------------------------------------------------------------*/
int APIENTRY _tWinMain(HINSTANCE hInstance, HINSTANCE, LPTSTR, int nCmdShow)
{
    char msg[512];

    // --- 1. Load mesh ---
    LoadBunny();
    sprintf_s(msg, sizeof(msg), "Loaded %d triangles, %d vertices worth of normals.",
              (int)g_triangleList.size(), (int)g_normalList.size());
    OutputDebugStringA(msg);
    OutputDebugStringA("\n");

    // --- 2. Build BVH over original mesh ---
    BuildBVH();
    OutputDebugStringA("BVH built.\n");

    // --- 3. Generate SDF (resolution = 64 for quick test) ---
    GenerateSDF(64);
    sprintf_s(msg, sizeof(msg), "SDF generated: %dx%dx%d voxels, voxelSize=%.2f.\n",
              g_sdf.nx, g_sdf.ny, g_sdf.nz, g_sdf.voxelSize);
    OutputDebugStringA(msg);

    // --- 4. Render a slice for visualization ---
    SetBitmapSize(800, 800);
    RenderSDFSlice();

    // --- Window ---
    WNDCLASSEX wcex = {};
    wcex.cbSize        = sizeof(WNDCLASSEX);
    wcex.style         = CS_HREDRAW | CS_VREDRAW;
    wcex.lpfnWndProc   = WndProc;
    wcex.hInstance     = hInstance;
    wcex.hCursor       = LoadCursor(NULL, IDC_ARROW);
    wcex.hbrBackground = (HBRUSH)(COLOR_WINDOW+1);
    wcex.lpszClassName = _T("RemeshClass");
    RegisterClassEx(&wcex);

    HWND hWnd = CreateWindow(_T("RemeshClass"), _T("Remesh-Test: SDF + BVH"),
                             WS_OVERLAPPEDWINDOW,
                             CW_USEDEFAULT, 0, 860, 860,
                             NULL, NULL, hInstance, NULL);
    if (!hWnd) return FALSE;

    ShowWindow(hWnd, nCmdShow);
    UpdateWindow(hWnd);

    // Show stats in title
    sprintf_s(msg, sizeof(msg),
        "Remesh-Test | tris=%d  SDF=%dx%dx%d  vox=%.1f",
        (int)g_triangleList.size(), g_sdf.nx, g_sdf.ny, g_sdf.nz, g_sdf.voxelSize);
    SetWindowTextA(hWnd, msg);

    MSG wmsg;
    while (GetMessage(&wmsg, NULL, 0, 0))
    {
        TranslateMessage(&wmsg);
        DispatchMessage(&wmsg);
    }
    return (int)wmsg.wParam;
}

/*---------------------------------------------------------------------------*/
LRESULT CALLBACK WndProc(HWND hWnd, UINT message, WPARAM wParam, LPARAM lParam)
{
    switch (message)
    {
    case WM_KEYDOWN:
        if (wParam == 'B')        // B = switch to BVH ray visualisation
        {
            g_renderMode = RM_BVH_RAYS;
            RenderBVHRays();
            InvalidateRect(hWnd, NULL, FALSE);
        }
        else if (wParam == 'S')   // S = SDF slice
        {
            g_renderMode = RM_SDF_SLICE;
            RenderSDFSlice();
            InvalidateRect(hWnd, NULL, FALSE);
        }
        break;

    case WM_PAINT:
    {
        PAINTSTRUCT ps;
        HDC hdc = BeginPaint(hWnd, &ps);
        if (!g_bitmap.empty())
            SetDIBitsToDevice(hdc, 0, 0, g_width, g_height, 0, 0, 0, g_height,
                              &g_bitmap[0], g_bitmapInfo, DIB_RGB_COLORS);
        EndPaint(hWnd, &ps);
        break;
    }
    case WM_DESTROY:
        PostQuitMessage(0);
        break;
    default:
        return DefWindowProc(hWnd, message, wParam, lParam);
    }
    return 0;
}

/*---------------------------------------------------------------------------*/
void SetBitmapSize(int width, int height)
{
    g_width  = width;
    g_height = height;

    g_bitmapInfo->bmiHeader.biSize          = sizeof(BITMAPINFOHEADER);
    g_bitmapInfo->bmiHeader.biWidth         = g_width;
    g_bitmapInfo->bmiHeader.biHeight        = -g_height; // top-down
    g_bitmapInfo->bmiHeader.biPlanes        = 1;
    g_bitmapInfo->bmiHeader.biBitCount      = 8;
    g_bitmapInfo->bmiHeader.biCompression   = BI_RGB;
    g_bitmapInfo->bmiHeader.biClrUsed       = 256;
    g_bitmapInfo->bmiHeader.biClrImportant  = 0;

    for (int i=0; i<256; ++i)
    {
        g_bitmapInfo->bmiColors[i].rgbRed   = i;
        g_bitmapInfo->bmiColors[i].rgbGreen = i;
        g_bitmapInfo->bmiColors[i].rgbBlue  = i;
    }
    g_bitmap.assign(width * height, 0);
}

/*---------------------------------------------------------------------------*/
void LoadBunny()
{
    FILE* file;
    fopen_s(&file, "bunny.ply", "rt");
    if (!file) { MessageBoxA(NULL,"bunny.ply not found","Error",MB_OK); return; }

    const int VERT_COUNT = 35947;
    const int FACE_COUNT = 69451;

    std::vector<TVector> vertexList;
    vertexList.reserve(VERT_COUNT);
    g_triangleList.reserve(FACE_COUNT);
    g_normalList.reserve(FACE_COUNT);
    g_faceNormals.reserve(FACE_COUNT);

    for (int i=0; i<VERT_COUNT; ++i)
    {
        float x,y,z,conf,intensity;
        fscanf_s(file, "%f %f %f %f %f", &x,&y,&z,&conf,&intensity);
        // Same transform as original KdTree-Test
        vertexList.push_back(TVector(220+x*2200, 220*2-y*2200, z*2200)*2);
    }

    std::vector<TVector> smoothNormals(VERT_COUNT, TVector(0,0,0));

    struct Face { int p0,p1,p2; };
    std::vector<Face> faceList;
    faceList.reserve(FACE_COUNT);

    for (int i=0; i<FACE_COUNT; ++i)
    {
        int num,p0,p1,p2;
        fscanf_s(file, "%d %d %d %d", &num,&p0,&p1,&p2);

        g_triangleList.push_back(TTriangle(vertexList[p0], vertexList[p1], vertexList[p2]));
        faceList.push_back({p0,p1,p2});

        TVector edge1 = vertexList[p1]-vertexList[p0];
        TVector edge2 = vertexList[p2]-vertexList[p0];
        TVector fn;
        TCross(&fn, &edge1, &edge2);

        // Store raw face normal for SDF sign
        TVector fnNorm;
        TNormalize(&fnNorm, &fn);
        g_faceNormals.push_back(fnNorm);

        // Accumulate for smooth normals
        smoothNormals[p0] += fnNorm;
        smoothNormals[p1] += fnNorm;
        smoothNormals[p2] += fnNorm;
    }

    for (int i=0; i<VERT_COUNT; ++i)
        TNormalize(&smoothNormals[i], &smoothNormals[i]);

    for (int i=0; i<FACE_COUNT; ++i)
    {
        TriangleNormal tn;
        tn.n0 = smoothNormals[faceList[i].p0];
        tn.n1 = smoothNormals[faceList[i].p1];
        tn.n2 = smoothNormals[faceList[i].p2];
        g_normalList.push_back(tn);
    }

    fclose(file);
}

/*---------------------------------------------------------------------------*/
void BuildBVH()
{
    g_bvh.Build(g_triangleList);
}

/*---------------------------------------------------------------------------*/
void GenerateSDF(int resolution)
{
    // Compute mesh bounding box
    TVector bmin( FLT_MAX, FLT_MAX, FLT_MAX);
    TVector bmax(-FLT_MAX,-FLT_MAX,-FLT_MAX);
    for (const TTriangle& t : g_triangleList)
    {
        for (int ax=0; ax<3; ++ax)
        {
            bmin[ax] = min(bmin[ax], min(t.pos0[ax], min(t.pos1[ax], t.pos2[ax])));
            bmax[ax] = max(bmax[ax], max(t.pos0[ax], max(t.pos1[ax], t.pos2[ax])));
        }
    }

    g_sdf.Init(bmin, bmax, resolution);
    g_sdf.Compute(g_bvh, g_triangleList, g_faceNormals);
}

/*---------------------------------------------------------------------------*/
// Render a Z-slice through the middle of the SDF.
// Negative (inside) = dark, positive (outside) = bright, surface = mid-gray.
void RenderSDFSlice()
{
    int sliceZ = g_sdf.nz / 2;

    // Find max abs distance for normalization
    float maxDist = 0;
    for (int y=0; y<g_sdf.ny; ++y)
    for (int x=0; x<g_sdf.nx; ++x)
    {
        float d = g_sdf.At(x, y, sliceZ);
        if (d < FLT_MAX) maxDist = max(maxDist, fabsf(d));
    }
    if (maxDist < 1e-6f) maxDist = 1;

    // Map grid to bitmap
    float scaleX = (float)g_width  / (float)g_sdf.nx;
    float scaleY = (float)g_height / (float)g_sdf.ny;

    for (int by=0; by<g_height; ++by)
    for (int bx=0; bx<g_width;  ++bx)
    {
        int gx = (int)(bx / scaleX);
        int gy = (int)(by / scaleY);
        if (gx >= g_sdf.nx) gx = g_sdf.nx-1;
        if (gy >= g_sdf.ny) gy = g_sdf.ny-1;

        float d = g_sdf.At(gx, gy, sliceZ);
        BYTE  col;
        if (d >= FLT_MAX)
            col = 0;
        else
        {
            // 128 = surface, <128 = inside (dark), >128 = outside (bright)
            float norm = d / maxDist;        // -1 .. +1
            col = (BYTE)max(0, min(255, (int)(128 + norm * 127)));
        }
        g_bitmap[by*g_width + bx] = col;
    }
}

/*---------------------------------------------------------------------------*/
// Shoot rays from the SDF iso-surface voxels back to the original mesh via BVH.
// Paint the hit triangle index (mod 256) to visualize triangle assignment.
void RenderBVHRays()
{
    // Walk the SDF, find voxels near the isosurface (|d| < voxelSize)
    // shoot a ray along -faceNormal toward the original mesh, record triIndex
    int sliceZ = g_sdf.nz / 2;

    float scaleX = (float)g_width  / (float)g_sdf.nx;
    float scaleY = (float)g_height / (float)g_sdf.ny;

    for (int by=0; by<g_height; ++by)
    for (int bx=0; bx<g_width;  ++bx)
    {
        int gx = (int)(bx / scaleX);
        int gy = (int)(by / scaleY);
        if (gx >= g_sdf.nx) gx = g_sdf.nx-1;
        if (gy >= g_sdf.ny) gy = g_sdf.ny-1;

        float d = g_sdf.At(gx, gy, sliceZ);
        BYTE  col = 0;

        if (fabsf(d) < g_sdf.voxelSize * 2.0f && d < FLT_MAX)
        {
            // Voxel near isosurface → shoot ray toward mesh center
            TVector p   = g_sdf.VoxelCenter(gx, gy, sliceZ);
            TVector dir(0,0,0);
            // Shoot inward: negate the approximate gradient
            if (gx>0 && gx<g_sdf.nx-1)
                dir.x = g_sdf.At(gx-1,gy,sliceZ) - g_sdf.At(gx+1,gy,sliceZ);
            if (gy>0 && gy<g_sdf.ny-1)
                dir.y = g_sdf.At(gx,gy-1,sliceZ) - g_sdf.At(gx,gy+1,sliceZ);
            dir.z = -1; // small push into the mesh for the 2D slice

            TVector nDir;
            TNormalize(&nDir, &dir);

            SimpleBVH::HitResult res;
            if (g_bvh.HitTest(p, nDir, res))
                col = (BYTE)((res.triIndex * 13) % 200 + 28); // spread colors
            else
                col = 64; // near-surface but no hit
        }
        else if (d < FLT_MAX)
        {
            // Just show the SDF slice as background
            col = (d < 0) ? 20 : 10;
        }
        g_bitmap[by*g_width + bx] = col;
    }
}
