;; Casier à tiroirs : un seul tiroir ouvert à la fois.
;; La condition protégée « tous les tiroirs sont fermés » est (libre).
(define (domain casier)
  (:requirements :strips :typing)
  (:types tiroir)
  (:predicates (libre) (ouvert ?t - tiroir) (ferme ?t - tiroir)
               (accede ?t - tiroir))
  (:action ouvrir
    :parameters (?t - tiroir)
    :precondition (and (libre) (ferme ?t))
    :effect (and (ouvert ?t) (not (ferme ?t)) (not (libre))))
  (:action acceder
    :parameters (?t - tiroir)
    :precondition (ouvert ?t)
    :effect (accede ?t))
  (:action fermer
    :parameters (?t - tiroir)
    :precondition (ouvert ?t)
    :effect (and (ferme ?t) (not (ouvert ?t)) (libre))))
