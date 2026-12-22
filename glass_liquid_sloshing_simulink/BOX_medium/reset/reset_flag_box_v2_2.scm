;; reset_flag_box_v2_2.scm — перезагрузка golden case по файлу-флагу (BOX_V2_2-fix1), v2
;;
;; Каждый golden case в Execute Commands перезагружает при сбросе САМ СЕБЯ:
;;   обучение, без графики:  (reset-if-flag)
;;   показ в окне Fluent:    (reset-to-golden-if-flag "vessel_box_medium_golden_view.cas.h5")
;;   показ + PNG-кадры:      (reset-to-golden-if-flag "vessel_box_medium_golden_png.cas.h5")
;;
;; reset-case-flag — та же папка reset, что DEFAULT_RESET_CASE_FLAG в UDF и rs в kinovaResetFcn.
;; golden-dir      — папка, где лежат golden case (пути целиком, без ~, со слешем в конце).
;; Data .h5 с тем же именем, что и case, Fluent читает сам.

(define reset-case-flag
  "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/glass_liquid_sloshing_simulink/BOX_V2_2_fix1_2026-11-15/reset/reset_case.ok")

(define golden-dir
  "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/glass_liquid_sloshing_simulink/BOX_V2_2_fix1_2026-11-15/")

;; если флаг есть — перечитать golden case с этим именем и убрать флаг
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

            ;; golden case не найден: флаг не трогаем, ResetFcn не получит подтверждения
            (format #t "ERROR: golden case not found: ~a~%" goldcas))

        ;; флага нет — ничего не делаем
        #f)))

;; обучение: golden case без графики (как в первой версии скрипта)
(define (reset-if-flag)
  (reset-to-golden-if-flag "vessel_box_medium_golden.cas.h5"))
