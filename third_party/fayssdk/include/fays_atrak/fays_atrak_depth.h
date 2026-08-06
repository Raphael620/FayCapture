#pragma once


#include "fays_atrak_types.h"


#if (defined (_WIN32) || defined(WIN64))
	#define FAYS_ATRAK_API __declspec(dllexport)
#else
    #define FAYS_ATRAK_API __attribute__((visibility("default")))
#endif


#ifdef __cplusplus
extern "C" {
#endif 



/****************************************************************************
 *  standard stereo-depth SDK
 ****************************************************************************/

/**
 * @brief Create a depth engine handle with configuration.
 *
 * @param[out] handle      Depth engine handle.
 * @param[in]  configPath  Path to stereo_depth.yaml configuration file.
 * @return 0 on success, non-zero on failure.
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_CreateHandleWithConfig         (void** handle, const char* configPath);

/**
 * @brief Destroy the depth engine handle and release all resources.
 *
 * @param[in] handle  Depth engine handle.
 * @return 0 on success, non-zero on failure.
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_DestroyHandle                  (void* handle);

/**
 * @brief Feed a vertically-stacked stereo image to the depth engine.
 *
 * The image is stacked top-bottom: upper half = left camera, lower half = right camera.
 *
 * @param[in] handle        Depth engine handle.
 * @param[in] pStereoImage  Stereo image (AIE_RAW8 or AIE_BGR8).
 * @return 0 on success, non-zero on failure.
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_FeedStereoImage                (void* handle, AtrakImage* pStereoImgae);

/**
 * @brief Feed the middle RGB camera image for depth-to-RGB alignment.
 *
 * Only meaningful when align_cam_id is set in stereo_depth.yaml.
 *
 * @param[in] handle      Depth engine handle.
 * @param[in] pRgbImage   RGB image (AIE_BGR8).
 * @return 0 on success, non-zero on failure.
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_FeedRGBImage                   (void* handle, AtrakImage* pStereoImgae);

/**
 * @brief Feed cam0 pose (T_w_cam0) for pointcloud transformation.
 * 
 * @param handle 
 * @param pPose 
 * @return Status code: 0 = Success, non-zero = Failure
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_FeedPose                       (void* handle, AtrakPose* pPose);

/**
 * @brief Get depth results.
 *
 * Caller must pre-allocate data buffers and is responsible for freeing them.
 *
 * @param[in]  handle        Depth engine handle.
 * @param[out] pDepthImage   Depth image (float, in meters). Caller allocates data buffer.
 * @param[out] pDispImage    Rectified raw disparity image (non-aligned, possibly downsampled). Caller allocates data buffer.
 * @param[out] pairedImg     Paired image aligned to depth (only valid if alignment enabled). Caller allocates data buffer.
 * @return 0 on success, non-zero on failure.
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_GetDepthImage                  (void* handle, AtrakDepthImage* pDepthImage,  AtrakDepthImage* pDispImage, AtrakImage* pairedImg);

/**
 * @brief Get the rectified stereo image.
 *
 * Returns a vertically-stacked (top-bottom) rectified stereo image.
 * Caller must pre-allocate the data buffer and is responsible for freeing it.
 *
 * @param[in]  handle     Depth engine handle.
 * @param[out] pRectImage Rectified stereo image (BGR8). Caller allocates data buffer.
 * @return 0 on success, non-zero on failure.
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_GetRectifiedImage              (void* handle, AtrakImage* pRectImage);

/**
 * @brief Get the rectification matrices for the stereo pair.
 *
 * Caller allocates the AtrakRectifyInfo struct and is responsible for its lifetime.
 *
 * @param[in]  handle    Depth engine handle.
 * @param[out] pRectInfo Rectification info (R0, R1, P0, P1 matrices). Caller allocates.
 * @return 0 on success, non-zero on failure.
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_GetRectifyInfo                 (void* handle, AtrakRectifyInfo* pRectInfo);

/**
 * @brief Get the 3D point cloud from the latest depth frame.
 *
 * @param[in]  handle    Depth engine handle.
 * @param[out] pCloud    Point cloud buffer. Caller must pre-allocate pos (float[3N]) and rgb (uint32_t[N]) arrays.
 * @param[in]  maxPoints Maximum number of points to retrieve.
 * @return 0 on success, non-zero on failure.
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_GetPointcloud                  (void* handle, AtrakMap* pCloud, int maxPoints);

/**
 * @brief Bind a ViKit sensor handle to the depth engine.
 *
 * Call after FAYS_ATRAK_D_CreateHandleWithConfig
 *
 * @param depthHandle  Depth engine handle.
 * @param viKitHandle  ViKit sensor handle (from FAYS_VIK_CreateHandleWithConfig).
 * @return 0 on success, non-zero on failure.
 */
FAYS_ATRAK_API     int   FAYS_ATRAK_D_BindViKit                     (void* depthHandle, void* viKitHandle);

#ifdef __cplusplus
}
#endif 
