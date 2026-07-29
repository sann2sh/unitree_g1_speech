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
                if query in item_str:
                    results.append((cat, item))

        if not results:
            return "No matching records found for query: " + query

        # Format up to 3 results to save tokens
        formatted_results = []
        for cat, item in results[:3]:
            res = []
            name = item.get("name") or item.get("ward_number", "Unknown")
            res.append(f"Name: {name} ({cat.capitalize()})")
            if item.get("location"):
                res.append(f"Location: {item['location']}")
            if item.get("contact"):
                res.append(f"Contact: {item['contact']}")
            
            # Check employees for direct matches if the query was an employee name
            if "employees" in item:
                matched_emps = [e for e in item["employees"] if query in json.dumps(e, ensure_ascii=False).lower()]
                if matched_emps:
                    res.append("Matched Employees:")
                    for e in matched_emps[:2]:
                        emp_str = f"- {e.get('name', '')} ({e.get('position', '')})"
                        if e.get("phone"):
                            emp_str += f" - Phone: {e.get('phone')}"
                        res.append(emp_str)
                elif query in name.lower():
                    # If they matched the department, just list top 2 employees
                    res.append("Top Employees:")
                    for e in item["employees"][:2]:
                        emp_str = f"- {e.get('name', '')} ({e.get('position', '')})"
                        if e.get("phone"):
                            emp_str += f" - Phone: {e.get('phone')}"
                        res.append(emp_str)

            formatted_results.append("\n".join(res))
            
        summary = f"Found {len(results)} matches. Showing top {len(formatted_results)}:\n\n"
        return summary + "\n\n---\n\n".join(formatted_results)
