;; slosh_camera.scm v3 - camera and frames for vessel_box_coarse_golden_view / _png (24.11.2026)
;;
;; Load in every session, like the reset script:  File -> Read -> Scheme...  or  (load "slosh_camera.scm")
;;
;; Execute Commands, in this order:
;;   reset   (reset-to-golden-if-flag "vessel_box_coarse_golden_png.cas.h5")   Iteration, Every 1
;;   center  (slosh-camera)                                                     Time Step, Every 10
;;   show    /display/objects/display slosh                                     Time Step, Every 10
;;   frame   (slosh-frame)                                                      Time Step, Every 10  (_png only)
;;
;; Camera. First frame after a reset (flow time went back): restores the saved view slosh_cam.
;;   slosh-cam-follow #f (default) - then /views/auto-scale: centres the box, keeps the angle,
;;                                   the zoom follows the box outline (changes a few % with tilt);
;;   slosh-cam-follow #t           - follows the centre of the cavity (volume average of the
;;                                   coordinates over zone fluid), angle and zoom stay as in slosh_cam.
;;   Before #t, check in the console with the calculation stopped (golden, Flow Time 0):
;;     /report/volume-integrals/volume-avg fluid () z-coordinate no                      -> 0.05
;;     (pick-a-real "/report/volume-integrals/volume-avg fluid () z-coordinate no" 1)   -> 0.05
;;   Other number - try slosh-cam-index 2; an error - keep #f.
;;   An error in an Execute Command stops the run, so a non-number never reaches the camera.
;;
;; Frames: frames/slosh_e<episode>_<frame>.png, e.g. frames/slosh_e002_00137.png.
;;   The episode number grows on the first frame after every reset, the frame number restarts at 00001.
;;   Fluent's %t / %i / %f repeat the names after every reset, and an existing file makes
;;   save-picture ask about overwriting - that would stop the coupled run. A file with the same name
;;   is deleted first, so move old frames away before a new session.
;;   Picture settings (png, 1280 x 720, background as in the window) are set at the first frame
;;   of every episode. The folder frames/ must exist in the Fluent working directory.
;;   Video of one episode (a frame is 10 ms, 50 fps = half speed, 100 fps = real time):
;;     ffmpeg -framerate 50 -i frames/slosh_e001_%05d.png -c:v libx264 -preset veryfast -pix_fmt yuv420p slosh_e001.mp4

(define slosh-cam-follow #f)
(define slosh-cam-dx 0.0)     ; Position - Target of slosh_cam, m
(define slosh-cam-dy -0.26)
(define slosh-cam-dz 0.15)
(define slosh-cam-index 1)    ; pick-a-real counts from the end of the printed output

(define slosh-frame-dir "frames/")
(define slosh-pic-x 1280)
(define slosh-pic-y 720)

(define slosh-cam-last-time 1e30)
(define slosh-frame-last-time 1e30)
(define slosh-episode 0)
(define slosh-frame-no 0)

(define (slosh-coord field)
  (pick-a-real (string-append "/report/volume-integrals/volume-avg fluid () " field " no")
               slosh-cam-index))

(define (slosh-camera)
  (let ((t (rpgetvar 'flow-time)))
    (if (< t slosh-cam-last-time)
        (ti-menu-load-string "/views/restore-view slosh_cam"))
    (set! slosh-cam-last-time t))
  (if slosh-cam-follow
      (let ((x (slosh-coord "x-coordinate"))
            (y (slosh-coord "y-coordinate"))
            (z (slosh-coord "z-coordinate")))
        (if (and (number? x) (number? y) (number? z))
            (begin
              (ti-menu-load-string (format #f "/views/camera/target ~a ~a ~a" x y z))
              (ti-menu-load-string (format #f "/views/camera/position ~a ~a ~a"
                                           (+ x slosh-cam-dx) (+ y slosh-cam-dy) (+ z slosh-cam-dz))))
            (begin
              (set! slosh-cam-follow #f)
              (format #t "slosh-camera: no cavity centre from pick-a-real, switching to auto-scale~%")
              (ti-menu-load-string "/views/auto-scale"))))
      (ti-menu-load-string "/views/auto-scale")))

(define (slosh-pad-str s width)
  (if (< (string-length s) width)
      (slosh-pad-str (string-append "0" s) width)
      s))

(define (slosh-pad n width)
  (slosh-pad-str (number->string n) width))

(define (slosh-picture-settings)
  (ti-menu-load-string "/display/set/picture/driver png")
  (ti-menu-load-string "/display/set/picture/invert-background? no")
  (ti-menu-load-string "/display/set/picture/use-window-resolution? no")
  (ti-menu-load-string (format #f "/display/set/picture/x-resolution ~a" slosh-pic-x))
  (ti-menu-load-string (format #f "/display/set/picture/y-resolution ~a" slosh-pic-y)))

(define (slosh-frame)
  (let ((t (rpgetvar 'flow-time)))
    (if (< t slosh-frame-last-time)
        (begin
          (set! slosh-episode (+ slosh-episode 1))
          (set! slosh-frame-no 0)
          (slosh-picture-settings)))
    (set! slosh-frame-last-time t))
  (set! slosh-frame-no (+ slosh-frame-no 1))
  (let ((name (string-append slosh-frame-dir "slosh_e" (slosh-pad slosh-episode 3)
                             "_" (slosh-pad slosh-frame-no 5) ".png")))
    (if (file-exists? name)
        (remove-file name))
    (ti-menu-load-string (string-append "/display/save-picture " name))))
