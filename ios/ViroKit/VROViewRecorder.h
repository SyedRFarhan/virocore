//
//  VROViewRecorder.h
//  ViroKit
//
//  Created by Raj Advani on 11/28/17.
//  Copyright © 2017 Viro Media. All rights reserved.
//
//  Permission is hereby granted, free of charge, to any person obtaining
//  a copy of this software and associated documentation files (the
//  "Software"), to deal in the Software without restriction, including
//  without limitation the rights to use, copy, modify, merge, publish,
//  distribute, sublicense, and/or sell copies of the Software, and to
//  permit persons to whom the Software is furnished to do so, subject to
//  the following conditions:
//
//  The above copyright notice and this permission notice shall be included
//  in all copies or substantial portions of the Software.
//
//  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
//  EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
//  MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
//  IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
//  CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
//  TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
//  SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

#import <Foundation/Foundation.h>
// GLKit does not exist on visionOS, and neither does the OpenGL view this recorder was
// built around. The rest of the class — AVFoundation capture, Photos saving, the watermark
// and screenshot paths — is platform-agnostic, and the VROView protocol needs the typedefs
// declared here, so the header has to parse on xros.
#if !TARGET_OS_VISION
#import <GLKit/GLKit.h>
#endif
#import <AVFoundation/AVFoundation.h>
#import <Photos/Photos.h>
#import <ImageIO/ImageIO.h>
#import <memory>
#import "VRORenderToTextureDelegate.h"

class VRODriver;
class VRORenderer;
class VROTexture;
class VRORenderTarget;
@class VROViewRecorder;

typedef void (^VROViewRecordingErrorBlock)(NSInteger errorCode);
typedef void (^VROViewWriteMediaFinishBlock)(BOOL success, NSURL *filePath, NSURL *gifPath, NSInteger errorCode);

static NSInteger const kVROViewErrorNone = -1;
static NSInteger const kVROViewErrorUnknown = 0;
static NSInteger const kVROViewErrorNoPermissions = 1;
static NSInteger const kVROViewErrorInitialization = 2;
static NSInteger const kVROViewErrorWriteToFile = 3;
static NSInteger const kVROViewErrorAlreadyRunning = 4;
static NSInteger const kVROViewErrorAlreadyStopped = 5;
static NSInteger const kVROViewErrorWriteGifToFile = 6;
static NSInteger const kVROViewErrorAudioFailure = 7;

static NSString *const kVROViewTempMediaDirectory = @"viro_media";
static NSString *const kVROViewAudioSuffix = @".m4a";
static NSString *const kVROViewImageSuffix = @".png";
static NSString *const kVROViewTempVideoSuffix = @"-temp.mp4";
static NSString *const kVROViewVideoSuffix = @".mp4";
static NSString *const kVROViewGifSuffix = @".gif";


/*
 A raw camera frame for a take without burned-in objects. `image` comes retained and
 belongs to the caller; `timestamp` is the frame's own capture time in seconds.
 */
struct VROCameraFrame {
    CVPixelBufferRef image;
    NSTimeInterval timestamp;
    CGImagePropertyOrientation orientation; // turns the sensor image upright in the interface
    float zoom;                             // the render zoom on screen, 1 = none
};

/*
 Fills in the latest camera frame, or returns NO when there is none. Called on the main thread.
 */
typedef BOOL (^VROCameraFrameProvider)(VROCameraFrame *frame);

class VROViewRecorderRTTDelegate : public VRORenderToTextureDelegate {
public:
    VROViewRecorderRTTDelegate(VROViewRecorder *recorder,
                               std::shared_ptr<VROTexture> texture,
                               std::shared_ptr<VRORenderer> renderer,
                               std::shared_ptr<VRODriver> driver);
    virtual ~VROViewRecorderRTTDelegate() {}
    
    void didRenderFrame(std::shared_ptr<VRORenderTarget> target,
                        std::shared_ptr<VRODriver> driver);
    
private:
    __weak VROViewRecorder *_recorder;
    std::shared_ptr<VROTexture> _texture;
    std::weak_ptr<VRORenderer> _renderer;
    std::shared_ptr<VRORenderTarget> _renderToTextureTarget;
};

/*
 Video recording and screenshot implementation for a GLKView.
 */
@interface VROViewRecorder : NSObject

#if !TARGET_OS_VISION
- (id)initWithView:(GLKView *)view
          renderer:(std::shared_ptr<VRORenderer>)renderer
            driver:(std::shared_ptr<VRODriver>)driver;
#endif
- (void)deleteGL;

- (void)startVideoRecording:(NSString *)fileName
           saveToCameraRoll:(BOOL)saveToCamera
                 errorBlock:(VROViewRecordingErrorBlock)errorBlock;

- (void)startVideoRecording:(NSString *)fileName
              withWatermark:(UIImage *)watermarkImage
                  withFrame:(CGRect)watermarkFrame
           saveToCameraRoll:(BOOL)saveToCamera
                 errorBlock:(VROViewRecordingErrorBlock)errorBlock;

- (void)startVideoRecording:(NSString *)fileName
                    gifFile:(NSString *)gifFile
              withWatermark:(UIImage *)watermarkImage
                  withFrame:(CGRect)watermarkFrame
           saveToCameraRoll:(BOOL)saveToCamera
                 errorBlock:(VROViewRecordingErrorBlock)errorBlock;

- (void)stopVideoRecordingWithHandler:(VROViewWriteMediaFinishBlock)completionHandler;
- (void)stopVideoRecordingWithHandler:(VROViewWriteMediaFinishBlock)completionHandler mergeAudioTrack:(NSURL *)audioPath;

- (void)takeScreenshot:(NSString *)fileName
      saveToCameraRoll:(BOOL)saveToCamera
 withCompletionHandler:(VROViewWriteMediaFinishBlock)completionHandler;
- (void)lockPixelBuffer;
- (void)setUseMicrophone:(BOOL)useMicrophone;

/*
 Settings for the recordings that start after this call; ignored while one is running.

 bitrate: video bits per second, 0 for the default (11 Mbps).
 burnInObjects: YES (the default) records the rendered view. NO records the camera frames from
 the camera frame provider instead, framed as on screen and with the same sound, so nothing the
 scene draws is in the video. A view without a provider always records the rendered view.
 */
- (void)setVideoBitrate:(int)bitrate burnInObjects:(BOOL)burnInObjects;
- (void)setCameraFrameProvider:(VROCameraFrameProvider)provider;

/*
 Manually overrides video recording parameters with a different width and
 height, instead of using the dimensions of the underlying GLView.
 */
- (void)setRecorderWidth:(int)width
                  height:(int)height;
@end
