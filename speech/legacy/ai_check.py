import os
from google import genai

# Initialize the client pointing to your Enterprise/Vertex track
client = genai.Client(
    vertexai=True,
    api_key=os.environ.get("GOOGLE_CLOUD_API_KEY"),
)

print("--- Available Models for Generation ---")
# Query the live platform directory
for model in client.models.list():
    if "generateContent" in model.supported_actions:
        print(f"Model ID: {model.name}")