//
//  VROCameraFrameRendererTest.mm
//
//  Runs the clean-take frame drawing on a Mac. From the virocore root:
//    clang++ -std=c++17 -fobjc-arc -Iios/ViroKit ViroRenderer/test/cameraframe/VROCameraFrameRendererTest.mm \
//      -framework Foundation -framework CoreImage -framework CoreVideo -framework CoreGraphics \
//      -framework ImageIO -o /tmp/cameraframe && /tmp/cameraframe
//

#import <Foundation/Foundation.h>
#include "VROCameraFrameRenderer.h"
#include <cmath>
#include <cstdio>

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static bool near(double a, double b, double tolerance) { return std::fabs(a - b) <= tolerance; }

// A sensor frame in ARKit's format: luma 60 on the left half, 200 on the right half,
// and a luma 120 band over the top quarter. Gray, so RGB equals luma.
static CVPixelBufferRef sensorFrame(size_t width, size_t height) {
    CVPixelBufferRef buffer = NULL;
    CVPixelBufferCreate(NULL, width, height, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
                        (__bridge CFDictionaryRef)@{ (id)kCVPixelBufferIOSurfacePropertiesKey : @{} }, &buffer);
    CVPixelBufferLockBaseAddress(buffer, 0);
    uint8_t *luma = (uint8_t *)CVPixelBufferGetBaseAddressOfPlane(buffer, 0);
    size_t lumaRow = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0);
    for (size_t y = 0; y < height; y++) {
        for (size_t x = 0; x < width; x++) {
            luma[y * lumaRow + x] = y < height / 4 ? 120 : (x < width / 2 ? 60 : 200);
        }
    }
    uint8_t *chroma = (uint8_t *)CVPixelBufferGetBaseAddressOfPlane(buffer, 1);
    memset(chroma, 128, CVPixelBufferGetBytesPerRowOfPlane(buffer, 1) * CVPixelBufferGetHeightOfPlane(buffer, 1));
    CVPixelBufferUnlockBaseAddress(buffer, 0);
    return buffer;
}

static CVPixelBufferRef outputFrame(size_t width, size_t height) {
    CVPixelBufferRef buffer = NULL;
    CVPixelBufferCreate(NULL, width, height, kCVPixelFormatType_32BGRA,
                        (__bridge CFDictionaryRef)@{ (id)kCVPixelBufferIOSurfacePropertiesKey : @{} }, &buffer);
    return buffer;
}

// Green at a place given as fractions from the top left.
static int at(CVPixelBufferRef buffer, double fx, double fy) {
    CVPixelBufferLockBaseAddress(buffer, kCVPixelBufferLock_ReadOnly);
    const uint8_t *base = (const uint8_t *)CVPixelBufferGetBaseAddress(buffer);
    size_t x = (size_t)(fx * (CVPixelBufferGetWidth(buffer) - 1));
    size_t y = (size_t)(fy * (CVPixelBufferGetHeight(buffer) - 1));
    int value = base[y * CVPixelBufferGetBytesPerRow(buffer) + x * 4 + 1];
    CVPixelBufferUnlockBaseAddress(buffer, kCVPixelBufferLock_ReadOnly);
    return value;
}

int main() {
    @autoreleasepool {
        // Portrait phone, 4:3 sensor: full height, a narrow center strip.
        CGRect crop = VROCameraFrameCrop(CGRectMake(0, 0, 1440, 1920), CGSizeMake(1206, 2622), 1);
        CHECK(near(crop.size.height, 1920, 0.01), "height %.2f", crop.size.height);
        CHECK(near(crop.size.width, 1920.0 * 1206 / 2622, 0.01), "width %.2f", crop.size.width);
        CHECK(near(CGRectGetMidX(crop), 720, 0.01) && near(CGRectGetMidY(crop), 960, 0.01), "not centered");
        CGRect zoomed = VROCameraFrameCrop(CGRectMake(0, 0, 1440, 1920), CGSizeMake(1206, 2622), 2);
        CHECK(near(zoomed.size.width, crop.size.width / 2, 0.01) && near(CGRectGetMidX(zoomed), 720, 0.01), "zoom 2");
        CHECK(CGRectIsNull(VROCameraFrameCrop(CGRectZero, CGSizeMake(10, 10), 1)), "empty extent");

        CIContext *context = VROCameraFrameCreateContext();
        CVPixelBufferRef sensor = sensorFrame(1920, 1440);

        // Landscape right: the sensor image as it is.
        CVPixelBufferRef landscape = outputFrame(1920, 1440);
        CHECK(VROCameraFrameRender(context, sensor, kCGImagePropertyOrientationUp, 1, nil, landscape), "render");
        CHECK(near(at(landscape, 0.25, 0.1), 120, 3), "top %d", at(landscape, 0.25, 0.1));
        CHECK(near(at(landscape, 0.25, 0.6), 60, 3), "left %d", at(landscape, 0.25, 0.6));
        CHECK(near(at(landscape, 0.75, 0.6), 200, 3), "right %d", at(landscape, 0.75, 0.6));
        CHECK(near(at(landscape, 0, 0.6), 60, 3) && near(at(landscape, 1, 0.6), 200, 3), "edges blend");

        // Portrait: a quarter turn clockwise. The sensor's left is the top, its top is the right.
        CVPixelBufferRef portrait = outputFrame(1440, 1920);
        CHECK(VROCameraFrameRender(context, sensor, kCGImagePropertyOrientationRight, 1, nil, portrait), "render");
        CHECK(near(at(portrait, 0.3, 0.25), 60, 3), "portrait top %d", at(portrait, 0.3, 0.25));
        CHECK(near(at(portrait, 0.3, 0.75), 200, 3), "portrait bottom %d", at(portrait, 0.3, 0.75));
        CHECK(near(at(portrait, 0.95, 0.5), 120, 3), "portrait right %d", at(portrait, 0.95, 0.5));

        // Zoom 4 around the center leaves the band out.
        CHECK(VROCameraFrameRender(context, sensor, kCGImagePropertyOrientationUp, 4, nil, landscape), "render");
        CHECK(near(at(landscape, 0.25, 0.02), 60, 3), "zoomed top %d", at(landscape, 0.25, 0.02));

        // An overlay stays on top where it draws.
        CIImage *overlay = [[CIImage imageWithColor:[CIColor colorWithRed:1 green:1 blue:1]]
                            imageByCroppingToRect:CGRectMake(0, 0, 1920, 144)];
        CHECK(VROCameraFrameRender(context, sensor, kCGImagePropertyOrientationUp, 1, overlay, landscape), "render");
        CHECK(near(at(landscape, 0.25, 0.97), 255, 1), "overlay %d", at(landscape, 0.25, 0.97));
        CHECK(near(at(landscape, 0.25, 0.6), 60, 3), "under overlay %d", at(landscape, 0.25, 0.6));

        CHECK(!VROCameraFrameRender(context, NULL, kCGImagePropertyOrientationUp, 1, nil, landscape), "nil source");

        // Cost at the sizes a phone uses, for a rough idea only: this is a Mac's GPU.
        CVPixelBufferRef sensor4k = sensorFrame(3840, 2160);
        CVPixelBufferRef screen = outputFrame(1206, 2622);
        NSDate *start = [NSDate date];
        for (int i = 0; i < 60; i++) {
            VROCameraFrameRender(context, sensor4k, kCGImagePropertyOrientationRight, 1, nil, screen);
        }
        printf("4K to 1206x2622: %.2f ms a frame\n", -[start timeIntervalSinceNow] * 1000 / 60);

        CVPixelBufferRelease(sensor); CVPixelBufferRelease(landscape); CVPixelBufferRelease(portrait);
        CVPixelBufferRelease(sensor4k); CVPixelBufferRelease(screen);
    }
    printf(failures ? "%d failed\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
