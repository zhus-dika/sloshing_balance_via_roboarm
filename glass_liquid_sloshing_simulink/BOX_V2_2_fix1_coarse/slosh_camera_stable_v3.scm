;; slosh_camera_stable_v3.scm | Fluent 25.1 | moving vessel, white 1280 x 720 PNG | 24.12.2026
;; Load once per Fluent session INSTEAD OF every earlier slosh_camera*.scm. Units: m, s.
;;   (load "slosh_camera_stable_v3.scm")
;;
;; Execute Commands of the golden _png case (it is re-read at every reset, so save them there):
;;   reset   as before
;;   frame   (slosh-frame)   Time Step, 20
;;   center and show are no longer needed, switch them off. Left on, they only cost time.
;;
;; (slosh-frame) does everything in one call: reads the cavity centre, draws the scene slosh,
;; sets the whole camera, saves the PNG. However often it is called, it takes one picture per
;; 10 ms of flow time, and frame n is always flow time n x 10 ms.
;;
;; Before a run, golden _png loaded, flow time 0, calculation stopped:
;;   (slosh-test)      must end with "camera = centroid" and "PNG saved"
;; Again after turning the view with the mouse and after making the window narrow:
;; the pictures slosh_test_01, 02, 03 must be the same.
;;
;; Fluent stops the calculation at ANY error inside an Execute Command (seen on 24.12), and a
;; VOF case wants the phase before the field: "mixture z-coordinate", not "z-coordinate".

(define slosh-cam-zone "fluid")
(define slosh-cam-phase "mixture ")  ; "" in a single-phase case
(define slosh-cam-index 1)
(define slosh-cam-dy -0.26)  ; position minus target, x offset = 0
(define slosh-cam-dz 0.15)
(define slosh-field-height 0.18)  ; decrease for a closer view, width follows
;; Absolute path, the folder must exist, the slash at the end is needed
(define slosh-frame-dir "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/glass_liquid_sloshing_simulink/BOX_V2_2_fix1_coarse/frames/")
(define slosh-pic-x 1280)
(define slosh-pic-y 720)
(define slosh-frame-dt 0.01)     ; flow time between pictures
(define slosh-scan-frames 3000)  ; no episode is longer than this, frames

(define slosh-use-centre #t)
(define slosh-new-view #t)
(define slosh-last-time 1e30)
(define slosh-episode 0)
(define slosh-episode-open #f)
(define slosh-frame-no 0)

(define (slosh-coord field)
  (pick-a-real (string-append "/report/volume-integrals/volume-avg "
                              slosh-cam-zone " () " slosh-cam-phase field " no")
               slosh-cam-index))

(define (slosh-read-centre)
  (let* ((x (slosh-coord "x-coordinate"))
         (y (slosh-coord "y-coordinate"))
         (z (slosh-coord "z-coordinate")))
    (if (and (number? x) (number? y) (number? z)) (list x y z) #f)))

;; Position, target, up vector and field are absolute and are set before every picture, so the
;; mouse and the window cannot change them. Without a centre: slosh_cam + auto-scale + field.
;; restore-view only in the first picture of an episode: in every picture it threw the live
;; window back to the start point.
(define (slosh-apply-view centre)
  (if (or slosh-new-view (not centre))
      (ti-menu-load-string "/views/restore-view slosh_cam"))
  (set! slosh-new-view #f)
  (if centre
      (let* ((x (car centre)) (y (cadr centre)) (z (list-ref centre 2))
             (dy slosh-cam-dy) (dz slosh-cam-dz)
             (d (sqrt (+ (* dy dy) (* dz dz)))))
        ;; Up = (0,dz,-dy)/d is orthogonal to (0,dy,dz) and points upward.
        (ti-menu-load-string (format #f "/views/camera/position ~a ~a ~a"
                                     x (+ y dy) (+ z dz)))
        (ti-menu-load-string (format #f "/views/camera/target ~a ~a ~a" x y z))
        (ti-menu-load-string (format #f "/views/camera/up-vector 0 ~a ~a"
                                     (/ dz d) (/ (- 0.0 dy) d))))
      (ti-menu-load-string "/views/auto-scale"))
  (ti-menu-load-string (format #f "/views/camera/field ~a ~a"
                               (* slosh-field-height (/ (* 1.0 slosh-pic-x) slosh-pic-y))
                               slosh-field-height)))

(define (slosh-pad-str s width)
  (if (< (string-length s) width)
      (slosh-pad-str (string-append "0" s) width)
      s))

(define (slosh-pad n width)
  (slosh-pad-str (number->string n) width))

(define (slosh-picture-settings)
  (ti-menu-load-string "/display/set/picture/driver png")
  (ti-menu-load-string "/display/set/picture/invert-background? yes")
  (ti-menu-load-string "/display/set/picture/use-window-resolution? no")
  (ti-menu-load-string (format #f "/display/set/picture/x-resolution ~a" slosh-pic-x))
  (ti-menu-load-string (format #f "/display/set/picture/y-resolution ~a" slosh-pic-y)))

;; Never delete existing PNGs or prompt for overwrite during a long run.
(define (slosh-name episode frame)
  (string-append slosh-frame-dir "slosh_e" (slosh-pad episode 3)
                 "_" (slosh-pad frame 5) ".png"))

;; An episode number is taken if it has ANY frame, so a new run never mixes with an old one.
(define (slosh-episode-used? n)
  (let ((used #f))
    (do ((k 1 (+ k 1)))
        ((or used (> k slosh-scan-frames)))
      (if (file-exists? (slosh-name n k)) (set! used #t)))
    used))

(define (slosh-next-episode n)
  (if (slosh-episode-used? n)
      (slosh-next-episode (+ n 1)) n))

;; How many whole intervals slosh-frame-dt fit into the flow time t, counted up from n
(define (slosh-count n t)
  (let ((k n))
    (do ((j 0 (+ j 1)))
        ((> (* (+ k 1) slosh-frame-dt) (+ t 1e-6)))
      (set! k (+ k 1)))
    k))

(define (slosh-shoot name centre)
  (if (file-exists? name)
      (format #t "slosh: file exists, skipping ~a~%" name)
      (begin
        (ti-menu-load-string "/display/objects/display slosh")
        (slosh-apply-view centre)
        (ti-menu-load-string (string-append "/display/save-picture " name))
        (if (not (file-exists? name))
            (format #t "slosh: PNG NOT SAVED ~a - check the folder~%" name)))))

(define (slosh-centre-or-not)
  (let ((centre (if slosh-use-centre (slosh-read-centre) #f)))
    (if (and slosh-use-centre (not centre))
        (begin
          (set! slosh-use-centre #f)
          (format #t "slosh: centroid not read, camera = auto-scale from here on. Run (slosh-test).~%")))
    centre))

(define (slosh-frame)
  (let ((t (rpgetvar 'flow-time)))
    (if (< t slosh-last-time)            ; flow time went back: a new episode
        (begin
          (set! slosh-frame-no 0)
          (set! slosh-episode-open #f)))
    (set! slosh-last-time t)
    (let ((k (slosh-count slosh-frame-no t)))
      (if (> k slosh-frame-no)           ; the next 10 ms have passed
          (begin
            (set! slosh-frame-no k)
            (if (not slosh-episode-open)
                (begin
                  (set! slosh-episode (slosh-next-episode (+ slosh-episode 1)))
                  (set! slosh-episode-open #t)
                  (set! slosh-new-view #t)
                  (slosh-picture-settings)))
            (slosh-shoot (slosh-name slosh-episode k) (slosh-centre-or-not)))))))

;; Kept so that a golden case with the old center command still runs. Does nothing.
(define (slosh-camera) #f)

(define (slosh-test-name n)
  (let ((name (string-append slosh-frame-dir "slosh_test_" (slosh-pad n 2) ".png")))
    (if (file-exists? name) (slosh-test-name (+ n 1)) name)))

;; At flow time 0 the cavity centre is (0, 0, 0.050); the water centre is at 0.034.
(define (slosh-try phase)
  (set! slosh-cam-phase phase)
  (let ((c (slosh-read-centre)) (t (rpgetvar 'flow-time)))
    (format #t "slosh: centre with field \"~az-coordinate\" = ~a at t=~a~%" phase c t)
    (if (and c
             (or (> t 0)
                 (and (< (abs (car c)) 0.001)
                      (< (abs (cadr c)) 0.001)
                      (< (abs (- (list-ref c 2) 0.05)) 0.001))))
        c #f)))

;; Uses every function that a frame uses, but does not touch the episode and frame counters.
;; Only the first test restores slosh_cam; the next ones set the camera like a frame in the
;; middle of an episode, so they show whether the mouse and the window matter.
(define (slosh-test)
  (let* ((first (slosh-try "mixture "))
         (centre (if first first (slosh-try "")))
         (name (slosh-test-name 1)))
    (set! slosh-use-centre (if centre #t #f))
    (format #t "slosh: camera = ~a~%" (if centre "centroid" "auto-scale"))
    (slosh-picture-settings)
    (slosh-shoot name centre)
    (format #t "slosh: next episode ~a, frame number at this flow time ~a~%"
            (slosh-next-episode (+ slosh-episode 1))
            (slosh-count 0 (rpgetvar 'flow-time)))
    (if (file-exists? name)
        (format #t "slosh: PNG saved ~a~%" name))))
