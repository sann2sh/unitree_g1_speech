import os
import json

class DirectorySearchEngine:
    def __init__(self, profile_path):
        self.profile_path = profile_path
        self.data = {
            "departments": self._load_json("departments_full.json"),
            "wards": self._load_json("wards_full.json"),
            "clinics": self._load_json("clinics_full.json"),
            "contacts": self._load_json("contact.json")
        }

    def _load_json(self, filename):
        path = os.path.join(self.profile_path, filename)
        if os.path.exists(path):
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
        return []

    def search(self, query, category="all"):
        query = query.lower().strip()
        tokens = query.split()
        if not tokens:
            return "Empty search query."

        results = []
        categories_to_search = []
        if category in self.data:
            categories_to_search = [category]
        else:
            categories_to_search = list(self.data.keys())

        for cat in categories_to_search:
            for item in self.data[cat]:
                # Flatten the object to a string for simple substring search
                item_str = json.dumps(item, ensure_ascii=False).lower()
                # Token-based matching: all words in the query must be present anywhere in the item
                if all(token in item_str for token in tokens):
                    results.append((cat, item))

        if not results:
            return "No matching records found for query: " + query

        # Return up to 3 full JSON records. 
        # The LLM's context window can easily handle reading the full employee arrays.
        formatted_results = []
        for cat, item in results[:3]:
            formatted_results.append(f"--- {cat.upper()} MATCH ---\n" + json.dumps(item, ensure_ascii=False, indent=2))
            
        summary = f"Found {len(results)} matches. Showing top {len(formatted_results)}:\n\n"
        return summary + "\n\n".join(formatted_results)
