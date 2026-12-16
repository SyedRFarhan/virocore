//
//  VROCameraFrameRenderer.h
//  ViroKit
//
//  Draws a raw camera frame the way the AR view shows it: turned to the
//  interface orientation, center-cropped to the output's aspect, and cropped
//  again by the render zoom. Nothing the scene draws is in it. Used by
//  VROViewRecorder when a take must not have objects burned in.
//
//  Header-only, with no iOS-only API, so ViroRenderer/test/cameraframe can run
//  it on a Mac.
//

#ifndef VROCameraFrameRenderer_h
#define VROCameraFrameRenderer_h

#import <CoreImage/CoreImage.h>
#import <CoreVideo/CoreVideo.h>
#import <ImageIO/ImageIO.h>

/*
 The part of an upright camera image that fills an output of the given size:
 the center crop of ARKit's displayTransform, then 1/zoom of it.
 */
static inline CGRect VROCameraFrameCrop(CGRect extent, CGSize output, float zoom) {
    if (extent.size.width <= 0 || extent.size.height <= 0 || output.width <= 0 || output.height <= 0) {
        return CGRectNull;
    }
    CGFloat targetAspect = output.width / output.height;
    CGFloat width = extent.size.width;
    CGFloat height = extent.size.height;
    if (width / height > targetAspect) {
        width = height * targetAspect;
    } else {
        height = width / targetAspect;
    }
    if (zoom > 1.0f) {
        width /= zoom;
        height /= zoom;
    }
    return CGRectMake(CGRectGetMidX(extent) - width / 2.0, CGRectGetMidY(extent) - height / 2.0, width, height);
}

/*
 No color management, as in the GL path: camera values go to the encoder as they are.
 */
static inline CIContext *VROCameraFrameCreateContext() {
    return [CIContext contextWithOptions:@{ kCIContextWorkingColorSpace : [NSNull null],
                                            kCIContextOutputColorSpace : [NSNull null],
                                            kCIContextCacheIntermediates : @NO }];
}

/*
 Draws source into destination (BGRA). Overlay, when given, is already at the
 destination's size and goes on top. Blocks until the pixels are there, so call
 it off the main thread. Returns false when there is nothing to draw or
 the GPU refuses, as it does while the app is in the background.
 */
static inline bool VROCameraFrameRender(CIContext *context, CVPixelBufferRef source,
                                        CGImagePropertyOrientation orientation, float zoom,
                                        CIImage *overlay, CVPixelBufferRef destination) {
    if (!context || !source || !destination) {
        return false;
    }
    CGSize output = CGSizeMake(CVPixelBufferGetWidth(destination), CVPixelBufferGetHeight(destination));
    CIImage *image = [[CIImage imageWithCVPixelBuffer:source] imageByApplyingOrientation:orientation];
    CGRect crop = VROCameraFrameCrop(image.extent, output, zoom);
    if (CGRectIsNull(crop)) {
        return false;
    }
    // Clamped, so that scaling does not blend the frame's edge with black.
    CGAffineTransform toOutput = CGAffineTransformMakeScale(output.width / crop.size.width,
                                                            output.height / crop.size.height);
    toOutput = CGAffineTransformTranslate(toOutput, -crop.origin.x, -crop.origin.y);
    CGRect bounds = CGRectMake(0, 0, output.width, output.height);
    image = [[[image imageByClampingToExtent] imageByApplyingTransform:toOutput] imageByCroppingToRect:bounds];
    if (overlay) {
        image = [overlay imageByCompositingOverImage:image];
    }
    CIRenderDestination *target = [[CIRenderDestination alloc] initWithPixelBuffer:destination];
    target.colorSpace = nil;
    NSError *error = nil;
    CIRenderTask *task = [context startTaskToRender:image toDestination:target error:&error];
    return task && [task waitUntilCompletedAndReturnError:&error];
}

#endif /* VROCameraFrameRenderer_h */
