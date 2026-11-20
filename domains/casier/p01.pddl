(define (problem casier-3)
  (:domain casier)
  (:objects t1 t2 t3 - tiroir)
  (:init (libre) (ferme t1) (ferme t2) (ferme t3))
  ;; But strict : le but propre (accede t2) et l'obligation (libre).
  (:goal (and (accede t2) (libre))))
