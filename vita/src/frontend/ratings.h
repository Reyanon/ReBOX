// The games' ratings (issue #45): ux0:data/rebox/ratings.txt, written by ROM Copy when it copies (the user's own
// ratings over the ones of bestgames.ini), else the one shipped in the VPK. A line "set half-stars" (1 to 10), "#" a
// comment. This file is part of ReBOX. GPL-2.0-or-later.
#ifndef RBX_FRONTEND_RATINGS_H
#define RBX_FRONTEND_RATINGS_H

void rbx_ratings_load(void);            // (again when the file changed since the last load)
int rbx_rating(const char *set);        // half stars 1..10, 0: none (the user's own first)
// the user's own rating from the Info (0: none), kept in ux0:data/rebox/my_ratings.txt ("set half-stars", 0 = no rating)
// over ratings.txt; ROM Copy reads that file back when it copies to the card
void rbx_rating_set(const char *set, int half);
const char *rbx_rating_text(int half);  // "4.5", "4.0"; "" for 0

#endif
