cmake_minimum_required(VERSION 3.15)
project(relaxation_xp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# gAgent : kit dist/ produit par "cmake --install" dans gAgent, indiqué par
# -DGAGENT_DIST=<gAgent>/dist (ou tout préfixe connu de find_package).
# S-Planner : installé (/usr/local), trouvé par gAgent::gagent_splanner.
set(GAGENT_DIST "" CACHE PATH "Répertoire dist/ de gAgent")
if(GAGENT_DIST)
    list(APPEND CMAKE_PREFIX_PATH "${GAGENT_DIST}")
    set(CMAKE_BUILD_RPATH "${GAGENT_DIST}/lib")
endif()

find_package(gAgent 2.0 REQUIRED)

# Vérification de la chaîne : gAgent + S-Planner + analyse causale.
add_executable(smoke src/xp/smoke.cpp)
target_link_libraries(smoke PRIVATE gAgent::gagent gAgent::gagent_splanner)
target_compile_definitions(smoke PRIVATE
    XP_DOMAINS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/domains")

# Les expériences X1–X7 s'ajouteront ici (une cible par expérience).

# Simulateur du casier : X1, X2, X3, X7 (et X6 en partie).
add_executable(casier_sim src/xp/casier_sim.cpp)
target_link_libraries(casier_sim PRIVATE gAgent::gagent gAgent::gagent_splanner)

# Calibrage de Δ_com et Δ_plan en mode réel (un processus par agent, ZeroMQ).
add_executable(calibrage src/xp/calibrage.cpp)
target_link_libraries(calibrage PRIVATE gAgent::gagent gAgent::gagent_splanner)

# Simulateur du distributeur : X5 (buts rendus atteignables, transferts partiels).
add_executable(distrib_sim src/xp/distrib_sim.cpp)
target_link_libraries(distrib_sim PRIVATE gAgent::gagent gAgent::gagent_splanner)
