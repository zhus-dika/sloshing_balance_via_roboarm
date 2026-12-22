;; reset_flag_box_coarse.scm — перезагрузка golden case по файлу-флагу (BOX_V2_2-fix1, coarse)
;; Execute Commands:
;;   обучение:   (reset-if-flag)
;;   окно:       (reset-to-golden-if-flag "vessel_box_coarse_golden_view.cas.h5")
;;   окно + PNG: (reset-to-golden-if-flag "vessel_box_coarse_golden_png.cas.h5")

(define reset-case-flag
  "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/glass_liquid_sloshing_simulink/BOX_V2_2_fix1_coarse/reset/reset_case.ok")

(define golden-dir
  "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/glass_liquid_sloshing_simulink/BOX_V2_2_fix1_coarse/")

(define (reset-to-golden-if-flag golden-name)
  (let ((goldcas (string-append golden-dir golden-name)))
    (if (file-exists? reset-case-flag)
        (if (file-exists? goldcas)
            (begin
              (ti-menu-load-string
               (string-append "/file/read-case-data " goldcas " \nOK\n"))
              (if (remove-file reset-case-flag)
                  (format #t "reset.ok processed → CASE reloaded: ~a~%" golden-name)
                  (format #t "Warning: can't delete reset_case.ok~%")))
            (format #t "ERROR: golden case not found: ~a~%" goldcas))
        #f)))

(define (reset-if-flag)
  (reset-to-golden-if-flag "vessel_box_coarse_golden.cas.h5"))
